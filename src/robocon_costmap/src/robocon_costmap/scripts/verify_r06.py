#!/usr/bin/env python3
"""只在空闲本地域执行。晚加入并串行回放场地图，独立校验三路结果。"""
import argparse
import csv
import hashlib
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


def capture(out, count):
    log = out/'field.log'
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rclpy.init()
    node = rclpy.create_node('check_r06')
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
        proc = subprocess.Popen([str(root/'run.sh'), 'rviz:=false'], env=env, stdout=f,
                                stderr=f, start_new_session=True)
        try:
            wait(lambda: 'cost_ms=' in log.read_text())
            subs = [node.create_subscription(OccupancyGrid if k==3 else GridMap,
                    '/robocon/'+name, lambda msg, k=k: receive(k,msg), qos)
                    for k,name in enumerate(topics)]
            wait(lambda: len(received)==4)
            for name in topics:
                assert node.count_publishers('/robocon/'+name) == 1, '域内有其他发布者'
            node.destroy_subscription(subs[0])
            src,t,c,v = [received[k][1] for k in range(4)]
            assert t.header == c.header == v.header == src.header
            assert src.info == t.info == c.info and v.info.map_load_time == src.header.stamp
            assert t.layers == src.layers+names and c.layers == ['terrain_cost']
            assert all(i.data.tobytes()==j.data.tobytes() for i,j in zip(src.data,t.data))
            print('late join OK',src.header)
            pub = node.create_publisher(GridMap,'/robocon/'+topics[0],qos)
            wait(lambda: pub.get_subscription_count()==1)
            for _ in range(count):
                received.clear()
                src.header.stamp = node.get_clock().now().to_msg()
                start = time.perf_counter_ns()
                pub.publish(src)
                wait(lambda: len(received)==3)
                measured.append([(received[k][0]-start)/1e6 for k in (1,2,3)])
                for k,ref in enumerate([t,c,v],1):
                    msg = received[k][1]
                    assert msg.header == src.header
                    if k==3:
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
            wait(lambda: log.read_text().count('cost_ms=') == count+1)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=12)
            node.destroy_node()
            rclpy.shutdown()
    conversion = [float(x) for x in re.findall(r'cost_ms=([0-9.]+)',log.read_text())][1:]
    data = np.c_[conversion,measured,np.max(measured,axis=1)]
    columns = 'cost_ms,t_ms,c_ms,v_ms,all_ms'
    np.savetxt(out/'timing.csv',data,delimiter=',',fmt='%.6f',header=columns,comments='')
    for key,vector in zip(columns.split(','),data.T):
        print(key, len(vector),'mean / p95', vector.mean(),np.percentile(vector,95))
    return t,c,v


def check(t,c,v,out):
    meta = yaml.safe_load((pkg/'maps/elevation.yaml').read_text())
    w,h,r = meta['width'],meta['height'],meta['resolution']
    g = v.info
    assert (g.width,g.height,g.resolution)==(w,h,np.float32(r))
    assert (g.origin.orientation.x,g.origin.orientation.y,g.origin.orientation.z,
            g.origin.orientation.w,g.origin.position.z)==(0,0,0,1,0)
    origin = [g.origin.position.x,g.origin.position.y]
    np.testing.assert_allclose(origin,meta['origin'],rtol=0,atol=1e-12)
    assert t.header.frame_id == meta['frame_id']
    iy,ix = np.indices((h,w))
    x = origin[0]+(ix+.5)*g.resolution
    y = origin[1]+(iy+.5)*g.resolution
    base = root/'evidence/final/cells.csv'
    print('R05 sha256',hashlib.sha256(base.read_bytes()).hexdigest())
    old = np.genfromtxt(base,delimiter=',',names=True,dtype=None,encoding='utf8').reshape(h,w)
    assert np.array_equal(old['ix'],ix) and np.array_equal(old['iy'],iy)
    # 格心导出使用源图双精度分辨率，另核对显示消息单精度坐标。
    mx = np.round(origin[0]+(ix+.5)*r, 10)
    my = np.round(origin[1]+(iy+.5)*r, 10)
    np.testing.assert_array_equal(mx, old['x_m'])
    np.testing.assert_array_equal(my, old['y_m'])
    delta = np.maximum(abs(x-old['x_m']),abs(y-old['y_m']))
    print('max center delta m',delta.max())
    assert delta.max() < 1e-5

    def decode(msg, name):
        # 从收到的显示格心反查相对 GridMap 右上边界的距离，独立处理循环起点。
        info = msg.info
        assert [info.pose.position.x,info.pose.position.y] == meta['center']
        assert [info.length_x,info.length_y] == meta['length'] and info.resolution==r
        a = msg.data[msg.layers.index(name)]
        assert [d.size for d in a.layout.dim]==[h,w] and a.layout.data_offset==0
        u = np.floor((info.pose.position.x+info.length_x/2-x)/r).astype(int)
        b = np.floor((info.pose.position.y+info.length_y/2-y)/r).astype(int)
        assert u.min()==b.min()==0 and u.max()==w-1 and b.max()==h-1
        indices = (u+msg.outer_start_index)%w + ((b+msg.inner_start_index)%h)*w
        assert np.unique(indices).size==w*h
        return np.asarray(a.data)[indices]

    for layer in names:
        np.testing.assert_array_equal(decode(t,layer),old[layer].astype('f'))
    for layer,file in meta['layers'].items():
        np.testing.assert_array_equal(decode(t,layer),np.loadtxt(pkg/'maps'/file,dtype='f',delimiter=','))
    T,C,V = decode(t,'traversability'),decode(c,'terrain_cost'),np.asarray(v.data).reshape(h,w)
    valid = np.isfinite(T)&(T>=0)&(T<=1)
    center = np.isnan(decode(t,'terrain_elevation'))
    reason = np.where(center,'center',np.where(~valid,'window','valid'))
    np.testing.assert_array_equal(reason,old['reason'])
    expected = np.full(T.shape,255,dtype=int)
    expected[valid] = np.floor(252*(1-T[valid].astype('d'))+.5)
    shown = np.where(valid,(expected*99+126)//252,-1)
    errors = [np.count_nonzero(a) for a in (C!=expected,V!=shown,
              ((C==255)!=~valid)|((V==-1)!=~valid),delta>=1e-5)]
    print('R05 layers exact. C/V/unknown/coordinate errors',errors)
    assert not any(errors)
    C = C.astype(int)
    known = C[valid]
    print('shape',w,h,'known unknown center window',known.size,T.size-known.size,
          center.sum(),(reason=='window').sum())
    print('C min median p95 max mean',*np.percentile(known,[0,50,95,100]),known.mean())
    for lo,hi in [(0,0),(1,50),(51,100),(101,150),(151,200),(201,252)]:
        print(lo,hi,((known>=lo)&(known<=hi)).sum())
    np.savetxt(out/'distribution.csv',np.c_[np.arange(253),np.bincount(known,minlength=253)],
               fmt='%d',delimiter=',',header='C,known_cells',comments='')
    labels = old['reference_id']
    for code in [8,1,5,7,6,3]:
        mask = (labels==code)&valid
        if mask.any():
            k = np.argmin(np.where(mask,T,2))
            print('id',code,mask.sum(),np.percentile(C[mask],[0,50,100]),
                  'min T sample',old['x_m'].flat[k],old['y_m'].flat[k],T.flat[k],C.flat[k],V.flat[k])
    with (out/'cells_r06.csv').open('w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['ix','iy','x_m','y_m','T','C','V','reason','reference_id'])
        writer.writerows(zip(ix.flat,iy.flat,mx.flat,my.flat,T.astype('d').flat,
                             C.flat,V.flat,reason.flat,labels.flat))
    plot(out,T,C,V,valid,meta)


def plot(out,T,C,V,valid,meta):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib import font_manager as fm
    font = Path('/mnt/c/Windows/Fonts/msyh.ttc')
    family = 'Noto Sans CJK SC'
    if font.exists():
        fm.fontManager.addfont(str(font))
        family = fm.FontProperties(fname=str(font)).get_name()
    plt.rcParams.update({'font.family':family,'axes.unicode_minus':False,'font.size':11,
                         'text.color':'#183449','axes.labelcolor':'#294557',
                         'axes.edgecolor':'#79909b','xtick.color':'#466273','ytick.color':'#466273'})
    fig,axs = plt.subplots(3,1,figsize=(12,14))
    fig.subplots_adjust(left=.08,right=.87,top=.914,bottom=.06,hspace=.27)
    fig.text(.08,.965,'ROBOCON 2027    /    R06     场地评分与地形代价',fontsize=21,weight='bold')
    fig.text(.08,.94,'同一帧 · 统一世界坐标（m）     青绿表示低代价，橙红表示高代价。',fontsize=12)
    fig.text(.71,.94,'■  洋红为未知格',color='#cd1682',fontsize=12)
    palette = LinearSegmentedColormap.from_list('cost',['#bdece0','#338e92','#ffd88b','#e47848','#932641'])
    ox,oy = meta['origin']
    dx,dy = meta['length']
    for ax,data,limit,title in zip(axs,[T,C,V],[1,252,99],
            ['01    综合评分 T     /     高分更易通行','02    原始代价 C     /     未知值 255',
             '03    RViz 显示值 V     /     未知值 -1，非占据概率']):
        cmap = palette.reversed() if ax is axs[0] else palette.copy()
        cmap.set_bad('#cd1682')
        im = ax.imshow(np.ma.masked_where(~valid,data),origin='lower',extent=(ox,ox+dx,oy,oy+dy),
                       interpolation='nearest',cmap=cmap,vmin=0,vmax=limit)
        ax.set_title(title,loc='left',pad=8,fontsize=13)
        ax.set_ylabel('Y (m)')
        ax.set_xticks(range(-6,7))
        bar = fig.colorbar(im,cax=ax.inset_axes([1.025,0,.02,1]))
        bar.set_ticks(np.linspace(0,limit,5 if limit!=99 else 4))
    axs[-1].set_xlabel('X (m)')
    fig.savefig(out/'compare_r06.png',dpi=180)
    plt.close(fig)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    subprocess.run(['sha256sum','-c','docs/input.sha256'],cwd=pkg,check=True)
    check(*capture(args.output,30),args.output)
