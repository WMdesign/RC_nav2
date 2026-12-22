"""复用 O07 的晚订阅方法，切组并校验真实启动参数、两种编码和调试层。"""
from replay import (rclpy, C, QoSProfile, DurabilityPolicy, GridMap, OccupancyGrid,
                    Path, sp, np, sys, signal, time)


def check(root, group, offset, label, gui=False):
    profile = "optimized_o07" if label == "rollback" else "optimized_o08"
    node = rclpy.create_node("verify_o08_launch")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    messages = {}
    command = ["./run.sh","profile:="+profile]
    if offset is not None:
        command.append("outward_offset:="+offset)
    command.append("raw_view:=true")
    if not gui:
        command.append("rviz:=false")
    logpath = root/group/(label+".log")
    with logpath.open("w") as log:
        proc = sp.Popen(command,cwd=C.parents[1],stdout=log,stderr=log,start_new_session=True)
        try:
            time.sleep(4)
            for name in ["global_costmap_raw","global_costmap","debug"]:
                node.create_subscription(
                    OccupancyGrid if name == "global_costmap" else GridMap,
                    "/robocon/r07/"+name,lambda m,k=name: messages.update({k:m}),qos)
            end=time.monotonic()+30
            while len(messages)<3:
                if time.monotonic()>end or proc.poll() is not None:
                    raise RuntimeError(logpath.read_text()[-1500:])
                rclpy.spin_once(node,timeout_sec=.1)
            view=messages["global_costmap"]
            assert all(v.header == view.header for v in messages.values())
            assert (view.info.width,view.info.height)==(610,284)
            assert "offset=%.9f hard=EDT"%(float(offset or (0 if label=="rollback" else .2))) in logpath.read_text()
            with np.load(root/group/"layers.npz") as ref:
                np.testing.assert_array_equal(view.data,ref["display"].ravel())
                for name in ["global_costmap_raw","debug"]:
                    msg=messages[name]
                    for k,v in zip(msg.layers,msg.data):
                        np.testing.assert_array_equal(np.asarray(v.data)[::-1],ref[k].ravel())
            if gui:
                time.sleep(5)
                tree=sp.check_output(["xwininfo","-root","-tree"],text=True)
                window=next(s.split()[0] for s in tree.splitlines()
                            if "optimized_raw.rviz" in s and "RViz" in s)
                sp.run(["import","-window",window,str(root/group/"rviz.png")],check=True)
            print(*command,len(view.data),"cells OK",flush=True)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(25)
            node.destroy_node()


if __name__=="__main__":
    root=Path(sys.argv[1]).resolve()
    rclpy.init()
    try:
        for group,d in zip(("O07","A","B","C"),("0.00","0.10","0.20","0.30")):
            check(root,group,d,"launch",group=="B" and "--gui" in sys.argv)
        check(root,"B",None,"config_default")
        check(root,"O07",None,"rollback")
    finally:
        rclpy.shutdown()
    for index,invalid in enumerate(["nan","inf","-0.01","0.976","1.00"]):
        p=sp.run(["./run.sh","profile:=optimized_o08","rviz:=false","outward_offset:="+invalid],
                 cwd=C.parents[1],stdout=sp.PIPE,stderr=sp.STDOUT,timeout=15,text=True)
        (root/("reject%d.log"%index)).write_text(p.stdout)
        assert p.returncode!=0 and "outward_offset" in p.stdout
        print("rejected",invalid)
