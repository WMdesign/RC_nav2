#!/usr/bin/env python3
"""在空闲 ROS 域启动场地图，晚加入收图，串行重放并逐格核对。"""
from pathlib import Path
import os
import signal
import subprocess
import re
import time
import csv
import argparse
import yaml
import numpy as np
import rclpy
from grid_map_msgs.msg import GridMap
from rclpy.qos import QoSProfile, DurabilityPolicy

pkg = Path(__file__).resolve().parents[1]
names = ['terrain_elevation','step_height','slope_deg','roughness',
         'traversability_step','traversability_slope','traversability_roughness','traversability']


def capture(out, count):
    rclpy.init()
    n = rclpy.create_node('measure_field')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    log = out/'field.log'
    elapsed = []

    def wait(predicate):
        deadline = time.monotonic()+30
        while not predicate():
            if time.monotonic() > deadline:
                raise TimeoutError(log.read_text()[-1200:])
            rclpy.spin_once(n, timeout_sec=.05)

    with log.open('w') as f:
        process = subprocess.Popen(['ros2','launch','robocon_costmap','map.launch.py','rviz:=false'],
                                   stdout=f, stderr=f, start_new_session=True)
        try:
            wait(lambda: 'core_ms=' in log.read_text())
            inputs, results = [], []
            sub = n.create_subscription(GridMap, '/robocon/elevation_map', inputs.append, qos)
            n.create_subscription(GridMap, '/robocon/traversability_map',
                                  lambda msg: results.append((time.perf_counter_ns(), msg)), qos)
            wait(lambda: inputs and results)
            n.destroy_subscription(sub)
            src, ref = inputs[0], results.pop()[1]
            assert ref.header == src.header and ref.info == src.info
            assert ref.layers == src.layers+names and all(a.data.tobytes()==b.data.tobytes() for a,b in zip(ref.data,src.data))
            pub = n.create_publisher(GridMap, '/robocon/elevation_map', qos)
            wait(lambda: pub.get_subscription_count() == 1)
            for _ in range(count):
                src.header.stamp = n.get_clock().now().to_msg()
                start = time.perf_counter_ns()
                pub.publish(src)
                wait(lambda: results)
                end, msg = results.pop()
                assert msg.header == src.header and msg.info == ref.info
                assert msg.layers == ref.layers and all(
                    a.data.tobytes() == b.data.tobytes() for a,b in zip(msg.data,ref.data))
                elapsed.append((end-start)/1e6)
            wait(lambda: log.read_text().count('core_ms=') == count+1)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=12)
            n.destroy_node()
            rclpy.shutdown()
    core = [float(v) for v in re.findall(r'core_ms=([0-9.]+)',log.read_text())][1:]
    np.savetxt(out/'timing.csv', np.c_[core,elapsed], delimiter=',', fmt='%.6f',
               header='core_ms,roundtrip_ms', comments='')
    for tag, values in [('core',core), ('ROS',elapsed)]:
        print(tag, len(values), 'mean / p50 / p95 ms',np.mean(values),*np.percentile(values,[50,95]))
    return ref


def check(msg, out):
    meta = yaml.safe_load((pkg/'maps/elevation.yaml').read_text())
    labels = pkg/'docs/reference'
    assert all(meta[k] == v for k,v in yaml.safe_load((labels/'geometry.yaml').read_text()).items())
    ny, nx = meta['height'], meta['width']
    g, r = msg.info, meta['resolution']
    assert (msg.header.frame_id, g.resolution, g.length_x, g.length_y) == (
        meta['frame_id'],r,nx*r,ny*r)
    assert [g.pose.position.x,g.pose.position.y] == meta['center']
    assert msg.outer_start_index == msg.inner_start_index == 0
    a = {k: np.asarray(d.data).reshape(ny,nx)[::-1,::-1] for k,d in zip(msg.layers,msg.data)}
    for k, file in meta['layers'].items():
        np.testing.assert_array_equal(a[k],np.loadtxt(pkg/'maps'/file,dtype='f',delimiter=','))
    z,t = a[names[0]], a[names[-1]]
    for k in ('elevation','surface_elevation'):
        np.testing.assert_array_equal(z,a[k])
    # 独立计算本场地图的圆窗未知扩张。若存在其他失效原因，直接报错。
    missing = ~np.isfinite(z)
    unknown = missing.copy()
    radius = yaml.safe_load((pkg/'config/baseline.yaml').read_text())['traversability_node']['ros__parameters']['radius_m']
    n = int(np.ceil(radius/r))
    padded = np.pad(missing,n)
    for i in range(-n,n+1):
        for j in range(-n,n+1):
            if np.hypot(i,j)*r <= radius+1e-12:
                unknown |= padded[n+i:n+i+ny,n+j:n+j+nx]
    for k in names[1:]:
        np.testing.assert_array_equal(~np.isfinite(a[k]),unknown)
    for k in names[4:]:
        assert np.nanmin(a[k]) >= 0 and np.nanmax(a[k]) <= 1
    np.testing.assert_allclose(t,.4*a[names[4]]+.3*a[names[5]]+.3*a[names[6]],atol=1e-6)
    reason = np.where(missing,'center',np.where(unknown,'window','valid'))
    truth = np.loadtxt(labels/'truth.csv',delimiter=',',dtype=int)
    y,x = np.indices(z.shape)
    xx, yy = meta['origin'][0]+(x+.5)*r, meta['origin'][1]+(y+.5)*r
    with (out/'cells.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['ix','iy','x_m','y_m',*names,'reason','reference_id'])
        writer.writerows(zip(x.flat,y.flat,xx.round(8).flat,yy.round(8).flat,
                             *(a[k].flat for k in names),reason.flat,truth.flat))
    print('xy center',meta['center'],'shape',z.shape,'res',r,'layers',msg.layers)
    for k in msg.layers:
        print(k,np.nanmin(a[k]), np.nanmax(a[k]), 'missing',np.isnan(a[k]).sum())
    valid = t[~unknown]
    print('valid',len(valid),len(valid)/z.size,'P05/P50/P95',np.percentile(valid,[5,50,95]))
    print('low/high',*( (int(v.sum()),v.mean()) for v in (valid<.2,valid>.8)))
    print('center/window',missing.sum(),(unknown & ~missing).sum())
    print('id count missing window elevated_over_ground z_min z_max T_min median max T<0.8 T<0.2 min_xy')
    for code in (8,1,5,7,6,3):
        m = truth==code
        v = m & ~unknown
        i = np.argmin(np.where(v,t,2))
        print(code,m.sum(),(m&missing).sum(),(m&unknown&~missing).sum(),(m&(a['obstacle_height']>0)).sum(),
              *([z[v].min(),z[v].max(),t[v].min(),np.median(t[v]),t[v].max(),
                 (t[v]<.8).sum(),(t[v]<.2).sum(),xx.flat[i],yy.flat[i]] if v.any() else []))
    from plots import draw
    draw(out,a,names,meta,valid)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True,parents=True)
    check(capture(args.output,30),args.output)
