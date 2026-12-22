"""实启 A/C，晚订阅并逐格核对相同时间戳的两种显示和全部调试层。"""
from replay import (rclpy, C, QoSProfile, DurabilityPolicy, GridMap, OccupancyGrid,
                    Path, sp, np, sys, signal, time)


def check(root, group, gui):
    profile = "optimized_o07" if group == "C" else "optimized"
    node = rclpy.create_node("verify_o07_launch")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    messages = {}
    command = ["./run.sh", "profile:="+profile, "raw_view:=true"]
    if not gui:
        command.append("rviz:=false")
    with (root/group/"launch.log").open("w") as log:
        proc = sp.Popen(command, cwd=C.parents[1], stdout=log, stderr=log, start_new_session=True)
        try:
            time.sleep(4)
            for name in ["global_costmap_raw", "global_costmap", "debug"]:
                node.create_subscription(
                    OccupancyGrid if name == "global_costmap" else GridMap,
                    "/robocon/r07/"+name, lambda m, k=name: messages.update({k:m}), qos)
            end = time.monotonic()+30
            while len(messages) < 3:
                if time.monotonic() > end or proc.poll() is not None:
                    raise RuntimeError(profile)
                rclpy.spin_once(node, timeout_sec=.1)
            view = messages["global_costmap"]
            assert all(v.header == view.header for v in messages.values())
            with np.load(root/group/"layers.npz") as ref:
                np.testing.assert_array_equal(view.data, ref["display"].ravel())
                for name in ["global_costmap_raw", "debug"]:
                    msg = messages[name]
                    for k,v in zip(msg.layers,msg.data):
                        np.testing.assert_array_equal(np.asarray(v.data)[::-1],ref[k].ravel())
            if gui:
                time.sleep(6)
                tree = sp.check_output(["xwininfo","-root","-tree"], text=True)
                window = next(line.split()[0] for line in tree.splitlines()
                              if "optimized_raw.rviz" in line and "RViz" in line)
                sp.run(["import","-window",window,str(root/group/"rviz.png")], check=True)
            print(*command, len(view.data), "cells OK", flush=True)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(25)
            node.destroy_node()


if __name__ == "__main__":
    rclpy.init()
    try:
        for name in "AC":
            check(Path(sys.argv[1]).resolve(), name, "--gui" in sys.argv)
    finally:
        rclpy.shutdown()
