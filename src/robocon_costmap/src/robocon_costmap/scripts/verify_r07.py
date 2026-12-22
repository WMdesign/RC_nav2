#!/usr/bin/env python3
"""只在空闲本地域执行。晚加入并串行回放场地图，独立校验六路结果。"""
import argparse
import csv
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import numpy as np
import yaml
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid
from verify import names, pkg

root = pkg.parents[1]
topics = ['elevation_map', 'traversability_map', 'global_costmap_raw', 'global_costmap']


topics += ['r07/global_costmap_raw','r07/global_costmap','r07/debug']
layers = 'terrain_cost terrain_distance soft_inflation obstacle_mask obstacle_distance hard_inflation global_costmap'.split()


def capture(out, count=100, warm=10):
    log = out/'field.log'
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rclpy.init()
    node = rclpy.create_node('check_r07')
    measured = []
    received = {}

    def wait(predicate):
        end = time.monotonic()+25
        while not predicate():
            if time.monotonic() > end:
                raise TimeoutError(log.read_text()[-1000:])
            rclpy.spin_once(node, timeout_sec=.05)

    def receive(key, msg):
        tick = time.perf_counter_ns()
        assert key not in received, key
        received[key] = (tick, msg)

    env = {k:os.environ[k] for k in ['HOME','USER','ROS_DOMAIN_ID','PATH']}
    with log.open('w') as f:
        proc = subprocess.Popen([str(root/'run.sh'), 'profile:=baseline','rviz:=false'], env=env, stdout=f,
                                stderr=f, start_new_session=True)
        try:
            wait(lambda: 'cost_ms=' in log.read_text())
            subs = [node.create_subscription(OccupancyGrid if k in (3,5) else GridMap,
                    '/robocon/'+name, lambda msg, k=k: receive(k,msg), qos)
                    for k,name in enumerate(topics)]
            wait(lambda: len(received)==7)
            for name in topics:
                assert node.count_publishers('/robocon/'+name) == 1, '域内有其他发布者'
            node.destroy_subscription(subs[0])
            src,t,c,v,raw,view,debug = [received[k][1] for k in range(7)]
            assert raw.header == view.header == debug.header == src.header
            assert raw.info == debug.info == src.info
            assert raw.layers == ['global_costmap'] and debug.layers == layers
            assert view.info == v.info
            for name in topics[4:]:
                endpoint, = node.get_publishers_info_by_topic('/robocon/'+name)
                assert endpoint.qos_profile.durability == qos.durability
                assert endpoint.qos_profile.reliability == qos.reliability
                print(name, endpoint.qos_profile)
            assert t.header == c.header == v.header == src.header
            assert src.info == t.info == c.info and v.info.map_load_time == src.header.stamp
            assert t.layers == src.layers+names and c.layers == ['terrain_cost']
            assert all(i.data.tobytes()==j.data.tobytes() for i,j in zip(src.data,t.data))
            print('late join OK',src.header)
            pub = node.create_publisher(GridMap,'/robocon/'+topics[0],qos)
            wait(lambda: pub.get_subscription_count()==1)
            for _ in range(warm+count):
                received.clear()
                src.header.stamp = node.get_clock().now().to_msg()
                start = time.perf_counter_ns()
                pub.publish(src)
                wait(lambda: len(received)==6)
                measured.append([(received[k][0]-start)/1e6 for k in range(1,7)])
                for k,ref in enumerate([t,c,v,raw,view,debug],1):
                    msg = received[k][1]
                    assert msg.header == src.header
                    if k in (3,5):
                        assert msg.info.map_load_time == src.header.stamp
                        msg.info.map_load_time = ref.info.map_load_time
                        assert msg.info == ref.info and msg.data == ref.data
                    else:
                        assert msg.info == ref.info and msg.layers == ref.layers
                        assert msg.outer_start_index == ref.outer_start_index
                        assert msg.inner_start_index == ref.inner_start_index
                        assert len(msg.data)==len(ref.data) and all(
                            a.layout==b.layout and a.data.tobytes()==b.data.tobytes()
                            for a,b in zip(msg.data,ref.data))
            wait(lambda: log.read_text().count('cost_ms=') == warm+count+1)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=12)
            node.destroy_node()
            rclpy.shutdown()
    stages = [list(map(float,row.split(','))) for row in
              re.findall(r'R07 covered=\d+ unknown=\d+ ms=([0-9.,]+)',log.read_text())]
    assert len(stages) == count+warm+1
    measured = np.array(measured[warm:])
    data = np.c_[stages[1+warm:], measured[:,3:], measured[:,3:].max(axis=1), measured.max(axis=1)]
    columns = 'terrain_edt,soft,obstacle_edt,fusion,core,raw_ros,view_ros,debug_ros,r07_all_ros,six_ros'
    np.savetxt(out/'timing.csv',data,delimiter=',',fmt='%.6f',header=columns,comments='')
    for key,vector in zip(columns.split(','),data.T):
        print(key,len(vector),'mean / P50 / P95',vector.mean(),*np.percentile(vector,[50,95]))
    return c,v,raw,view,debug


def brute(t,mask,res):
    # 独立枚举所有源与目标的格心距离，不调用生产 EDT 或权重表。
    iy,ix = np.indices(t.shape)
    dt = np.full(t.shape,np.inf)
    dm = dt.copy()
    best = np.zeros(t.shape)
    for y,x in np.argwhere((t>0)&(t<253)):
        dist = res*np.hypot(ix-x,iy-y)
        np.minimum(dt,dist,out=dt)
        k = dist <= .30+1e-14
        best[k] = np.maximum(best[k],t[y,x]*np.exp(-6.*dist[k]))
    for y,x in np.argwhere(mask):
        np.minimum(dm,res*np.hypot(ix-x,iy-y),out=dm)
    soft = np.floor(best).astype(int)
    hard = np.where(mask,254,np.where(dm<=.070+1e-14,253,0))
    final = np.where(hard,hard,np.where(t==255,255,np.maximum(t,soft)))
    shown = np.select([final==255,final==254,final==253],[-1,100,99],(98*final+126)//252)
    return [t,dt,soft,mask,dm,hard,final,shown]


def check(c,v,raw,view,debug,out):
    meta = yaml.safe_load((pkg/'maps/elevation.yaml').read_text())
    w,h,r = meta['width'],meta['height'],meta['resolution']
    g = view.info
    ox,oy = meta['origin']
    assert (w,h)==(265,102) and (g.width,g.height,g.resolution)==(w,h,np.float32(r))
    assert (g.origin.orientation.x,g.origin.orientation.y,g.origin.orientation.z,
            g.origin.orientation.w,g.origin.position.z)==(0,0,0,1,0)
    assert c.header.frame_id == meta['frame_id'] and g.map_load_time == raw.header.stamp
    iy,ix = np.indices((h,w))
    x = g.origin.position.x+(ix+.5)*g.resolution
    y = g.origin.position.y+(iy+.5)*g.resolution
    old = np.genfromtxt(root/'evidence/r06/cells_r06.csv',delimiter=',',names=True,
                        dtype=None,encoding='utf8').reshape(h,w)
    assert np.array_equal(old['ix'],ix) and np.array_equal(old['iy'],iy)
    delta = np.maximum(abs(x-old['x_m']),abs(y-old['y_m']))
    print('max center delta m',delta.max())
    assert delta.max()<1e-5

    def read(msg,name):
        info = msg.info
        assert [info.pose.position.x,info.pose.position.y] == meta['center']
        assert [info.length_x,info.length_y]==meta['length'] and info.resolution==r
        a = msg.data[msg.layers.index(name)]
        assert [d.size for d in a.layout.dim]==[h,w] and a.layout.data_offset==0
        i = np.floor((info.pose.position.x+info.length_x/2-x)/r).astype(int)
        j = np.floor((info.pose.position.y+info.length_y/2-y)/r).astype(int)
        assert np.array_equal(i,w-1-ix) and np.array_equal(j,h-1-iy)
        addr = (i+msg.outer_start_index)%w+((j+msg.inner_start_index)%h)*w
        assert np.unique(addr).size==w*h
        return np.asarray(a.data)[addr]

    t = old['C'].astype(int)
    np.testing.assert_array_equal(t,read(c,'terrain_cost'))
    np.testing.assert_array_equal(old['V'],np.asarray(v.data).reshape(h,w))
    assert (t==255).sum()==252 and (t!=255).sum()==26778
    mask = np.zeros((h,w),int)
    # 独立核验使用 R06 随包碰撞体包围盒，当前场地四柱无旋转。圆桩仍按圆判定。
    objects = {}
    for obj in meta['collisions']:
        name = obj['name']
        if not name.startswith(('L_pile_', 'limit_frame_pillar_')):
            continue
        x0,y0,_ = obj['min']
        x1,y1,_ = obj['max']
        if obj['geometry']=='cylinder':
            dx = np.maximum(abs(old['x_m']-(x0+x1)/2)-r/2,0)
            dy = np.maximum(abs(old['y_m']-(y0+y1)/2)-r/2,0)
            inside = np.hypot(dx,dy)<(x1-x0)/2-1e-10
        else:
            inside = ((old['x_m']>x0-r/2+1e-10)&(old['x_m']<x1+r/2-1e-10)&
                      (old['y_m']>y0-r/2+1e-10)&(old['y_m']<y1+r/2-1e-10))
        assert inside.any() and not mask[inside].any()
        mask[inside]=1
        objects[name]=inside
        print(name,inside.sum(),'T',t[inside].tolist())
    assert len(objects)==10
    expected = brute(t,mask,r)
    actual = [read(debug,k).astype(float) for k in layers]+[np.asarray(view.data).reshape(h,w)]
    raw_diff = read(raw,"global_costmap")!=expected[6]
    assert not raw_diff.any()
    flags = []
    for key,a,b in zip(layers+['display'],actual,expected):
        err = np.abs(a-b)
        bad = err>(1e-5 if 'distance' in key else 0.)
        flags.append(bad)
        print(key,'diff',bad.sum(),'max error',err.max())
        assert np.isfinite(err).all() and not bad.any()
    soft,hard,cost = actual[2],actual[5],actual[6]
    covered = ((t==255)&(hard>0)).sum()
    assert (cost==255).sum()==(t==255).sum()-covered
    print('sources raised flat raised_final 253 254 covered unknown diagnostic_unknown',
          ((t>0)&(t<253)).sum(),(soft>t).sum(),((t==0)&(soft>0)).sum(),
          ((hard==0)&(cost>t)).sum(),(hard==253).sum(),(hard==254).sum(),covered,
          (cost==255).sum(),((t==255)&(soft>0)).sum())
    hist = np.bincount(cost.astype(int).ravel(),minlength=256)
    np.savetxt(out/'distribution.csv',np.c_[np.arange(256),hist],fmt='%d',delimiter=',',
               header='cost,count',comments='')
    for l,u in [(0,0),(1,50),(51,100),(101,150),(151,200),(201,252),(253,255)]:
        print(l,u,hist[l:u+1].sum())
    with (out/'cells_r07.csv').open('w',newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['ix','iy','x_m','y_m']+layers+['display']+
                    ['diff_'+k for k in layers+['display']]+['diff_raw','diff_xy','error_dt_m','error_dm_m'])
        for i,row in enumerate(old.flat):
            vals = [a.flat[i] if j in (1,4) else int(a.flat[i]) for j,a in enumerate(actual)]
            wr.writerow([row[k] for k in ('ix','iy','x_m','y_m')]+vals+
                        [int(b.flat[i]) for b in flags]+[int(raw_diff.flat[i]),int(delta.flat[i]>=1e-5),
                        vals[1]-expected[1].flat[i],vals[4]-expected[4].flat[i]])
    X,Y = old['x_m'],old['y_m']
    for name,l,u in [('west',1.60,1.96),('wall',1.96,2.04),('east',2.04,2.40)]:
        region = (X>l)&(X<u)&(Y>1.6)&(Y<2.4)
        print(name,region.sum(),'Tmax softmax hardcount mindist',
              t[region].max(),soft[region].max(),(hard[region]>0).sum(),actual[4][region].min())
        assert not hard[region].any()
    for col in (.58,1.42):
        for row in (-1.60,-2.44):
            inside=(np.abs(X-col)<.045-1e-10)&(np.abs(Y-row)<.045-1e-10)
            assert np.all(hard[inside]==254) and inside.any()
    for axis,lines in [('x',[-1.6,-2.44]),('y',[.58,1.42])]:
        for line in lines:
            u,b = (X,Y) if axis=='x' else (Y,X)
            center = 1. if axis=='x' else -2.02
            for t0 in np.unique(b[np.abs(b-line)<.045-1e-10]):
                # 柱体只需与格子部分相交。先找两侧实体格内缘，再从中扣除 253。
                line_cells = (b==t0)&(abs(u-center)<.50)
                seeds = line_cells&(mask==1)
                left = u[seeds&(u<center)].max()
                right = u[seeds&(u>center)].min()
                mid = line_cells&(u>left)&(u<right)
                free = mid&(hard==0)
                print('passage',axis,t0,'mask gap m',mid.sum()*r,
                      'nonhard m',free.sum()*r,'unknown',np.sum(cost[free]==255))
                assert not np.any(mask[mid]) and not np.any(hard[mid&(abs(u-center)<.1)])
                assert np.isclose(np.ptp(u[free])+r,free.sum()*r)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    subprocess.run(['sha256sum','-c','docs/input.sha256'],cwd=pkg,check=True)
    check(*capture(args.output),args.output)
