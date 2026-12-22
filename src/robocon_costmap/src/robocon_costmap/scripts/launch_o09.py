"""从实际启动入口晚订阅。检查六路元数据、编码和实际 RViz 渲染。"""
from replay import C, rclpy, QoSProfile, DurabilityPolicy, GridMap, OccupancyGrid, Path, sp, np, sys, signal, time
from verify_o08 import write, arrays
from PIL import Image
import io

def capture(path,title,previous):
    # 等待 GL 视口完成绘制，避免采到只有背景的初始化帧。
    for _ in range(40):
        time.sleep(.75)
        tree=sp.check_output(['xwininfo','-root','-tree'],text=True)
        for line in tree.splitlines():
            if title not in line or 'RViz' not in line or line.split()[0] in previous: continue
            data=sp.check_output(['import','-window',line.split()[0],'png:-'])
            img=np.asarray(Image.open(io.BytesIO(data)).convert('RGB'))
            h,w=img.shape[:2]
            if img[h//3:h*2//3,w//2:w*3//4,0].std()>8:
                path.write_bytes(data)
                print(path.name,w,h,flush=True)
                return
    raise RuntimeError('RViz 未完成渲染')

def check(root,g,profile,offset,label,gui=False,raw=True):
    cfg=['./run.sh','profile:='+profile]
    if offset: cfg+=['outward_offset:='+offset]
    cfg+=['raw_view:='+str(raw).lower()]
    if not gui: cfg+=['rviz:=false']
    ref=arrays((root/g if g!='O07' else C.parents[1]/'evidence/O08/O07')/'layers.npz')
    node=rclpy.create_node('o09_late_check')
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    names=['traversability_map','global_costmap_raw','global_costmap','r07/global_costmap_raw','r07/global_costmap','r07/debug']
    messages={}
    previous={s.split()[0] for s in sp.check_output(['xwininfo','-root','-tree'],text=True).splitlines() if 'RViz' in s} if gui else set()
    log=root/(label+'.log')
    with log.open('w') as f:
        proc=sp.Popen(cfg,cwd=C.parents[1],stdout=f,stderr=f,start_new_session=True)
        try:
            time.sleep(4)
            for i,name in enumerate(names):
                node.create_subscription(OccupancyGrid if i in (2,4) else GridMap,
                    '/robocon/'+name,lambda msg,j=i:messages.update({j:msg}),qos)
            end=time.monotonic()+35
            while len(messages)<6:
                if time.monotonic()>end or proc.poll()!=None: raise RuntimeError(log.read_text()[-1600:])
                rclpy.spin_once(node,timeout_sec=.1)
            h,w=ref['display'].shape
            ox,oy=(-7.1,-2.95) if g=='D' else (-7.75,-3.60)
            assert (w,h)==((558,232) if g=='D' else (610,284))
            rows=[]
            for i,name in enumerate(names):
                m=messages[i]
                assert m.header==messages[4].header and m.header.frame_id=='map'
                a=m.info
                if i in (2,4):
                    assert (a.width,a.height)==(w,h) and a.origin.orientation.w==1
                    x,y=a.origin.position.x,a.origin.position.y
                    t=ref['terrain_cost'].astype(int)
                    target=ref['display'] if i==4 else np.where(t==255,-1,(t*99+126)//252)
                    np.testing.assert_array_equal(m.data,target.ravel())
                    layers=['display']
                else:
                    assert m.inner_start_index==m.outer_start_index==0 and a.pose.orientation.w==1
                    np.testing.assert_allclose([a.length_x,a.length_y],[w*.025,h*.025],atol=1e-12,rtol=0)
                    x,y=a.pose.position.x-a.length_x/2,a.pose.position.y-a.length_y/2
                    layers=m.layers
                    assert len(m.data)==len(layers)>0
                    for k,v in zip(layers,m.data):
                        d=v.layout.dim
                        assert (d[0].size,d[1].size,d[0].stride,d[1].stride)==(h,w,w*h,w)
                        np.testing.assert_array_equal(np.asarray(v.data)[::-1],ref[k].ravel(),err_msg=k)
                np.testing.assert_allclose([x,y],[ox,oy],atol=1e-12,rtol=0)
                assert abs(a.resolution-.025)<1e-9
                rows.append(dict(group=g,topic='/robocon/'+name,width=w,height=h,origin_x=x,origin_y=y,
                                 resolution=a.resolution,frame=m.header.frame_id,layers='|'.join(layers)))
            write(root/(label+'.csv'),rows)
            if gui: capture(root/g/('raw.png' if raw else 'cost.png'),'optimized_raw.rviz' if raw else 'optimized.rviz',previous)
            print(*cfg,w,h,'6 topics OK',flush=True)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(30)
            node.destroy_node()

if __name__=='__main__':
    root=Path(sys.argv[1]).resolve()
    gui='--gui' in sys.argv
    rclpy.init()
    try:
        check(root,'B','optimized_o08','0.20','launch_B',gui)
        check(root,'D','optimized_o09',None,'launch_D',gui)
        if gui:
            check(root,'B','optimized_o08','0.20','cost_B',True,False)
            check(root,'D','optimized_o09',None,'cost_D',True,False)
        check(root,'T','optimized_o08','0.25','launch_T')
        check(root,'B','optimized_o08',None,'rollback_B')
        check(root,'O07','optimized_o07',None,'rollback_O07')
    finally:
        rclpy.shutdown()
    p=sp.run(['./run.sh','profile:=optimized_o09','outward_offset:=0.30','rviz:=false'],
        cwd=C.parents[1],stdout=sp.PIPE,stderr=sp.STDOUT,timeout=15,text=True)
    (root/'reject.log').write_text(p.stdout)
    assert p.returncode!=0 and 'outward_offset' in p.stdout
