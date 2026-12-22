"""复用同一输入和六路同帧计时，T 只在本进程覆盖 O08 的偏移。"""
from replay import C, read, replay, rclpy, Path, sys
from verify_o08 import write
import yaml

def run(root):
    opts=read(C/'config/optimized.yaml')['inflation']
    extra=read(C/'config/optimized_o07.yaml')
    cfg=read(C/'config/optimized_o09.yaml')
    folder=C/'maps/optimized_o07'
    q=read(folder/'elevation.yaml')['resolution']
    cut=(extra['padding_m']-cfg['padding_m'])/q
    d=cfg['boundary']['outward_offset']
    assert abs(cut-26)<1e-9 and abs(cfg['padding_m']-d-4*q)<1e-9 and d==.25
    timing=[]
    rclpy.init()
    try:
        for group,offset,n in [('B',.2,0),('T',d,0),('D',d,round(cut))]:
            params={**opts,**extra['inflation'],'boundary.outward_offset':offset}
            if n:
                params['output_crop_cells']=n
            dest=root/group
            if dest.exists(): raise FileExistsError(dest)
            a,values=replay(folder,dest,params,100,10)
            (dest/'options.yaml').write_text(yaml.safe_dump(params))
            keys='w h unknown peak_KiB core_mean core_p50 core_p95 core_max six_mean six_p50 six_p95 six_max'
            timing.append(dict(group=group,warm=10,frames=100,**dict(zip(keys.split(),values))))
            write(root/'timing.csv',timing)
    finally:
        rclpy.shutdown()

if __name__=='__main__':
    run(Path(sys.argv[1]).resolve())
