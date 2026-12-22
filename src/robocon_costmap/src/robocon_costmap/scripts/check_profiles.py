"""独立隔离域中实启两个 profile，检查晚订阅原始数据和显示，附可选真实界面截图。"""

from replay import *
import yaml

E = C.parents[1] / "evidence/optimization"
D = E / "O06"


def shot(key):
    time.sleep(5)
    tree = sp.check_output(["xwininfo", "-root", "-tree"], text=True)
    wid = next(
        row.split()[0] for row in tree.splitlines() if key + ".rviz" in row and "RViz" in row
    )
    sp.run(["import", "-window", wid, str(D / (key + ".png"))], check=True)


def check(profile, gui):
    q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n = rclpy.create_node("inspect_profile")
    data = {}
    p = profile == "optimized"
    gui = gui and p
    with (D / (profile + ".log")).open("w") as f:
        cmd = ["./run.sh", "profile:=" + profile, "rviz:=" + str(gui).lower()]
        proc = sp.Popen(cmd, stdout=f, stderr=f, start_new_session=True)
        try:
            time.sleep(3)
            for key in ["global_costmap_raw", "global_costmap", "debug"]:
                n.create_subscription(
                    OccupancyGrid if key == "global_costmap" else GridMap,
                    "/robocon/r07/" + key,
                    lambda m, k=key: data.update({k: m}),
                    q,
                )
            end = time.monotonic() + 22
            while len(data) < 3:
                assert time.monotonic() < end and proc.poll() == None
                rclpy.spin_once(n, timeout_sec=0.05)
            m = data["global_costmap"]
            assert all(a.header == m.header for a in data.values())
            if p:
                z = np.load(E / "O05/0.025/C/layers.npz")
                raw = z["global_costmap"]
                view = z["display"]
                for k, b in zip(data["debug"].layers, data["debug"].data):
                    assert np.array_equal(z[k].ravel(), np.asarray(b.data)[::-1]), k
            else:
                raw, view = np.loadtxt(
                    E / "baseline/cells_r07.csv", delimiter=",", skiprows=1, usecols=[10, 11]
                ).T
            assert np.array_equal(
                raw.ravel(), np.asarray(data["global_costmap_raw"].data[0].data)[::-1]
            )
            assert np.array_equal(view.ravel(), m.data)
            print(profile, "identical", raw.size, "debug", data["debug"].layers, flush=True)
            if gui:
                shot("optimized")
                cfg = yaml.safe_load((C / "rviz/optimized.rviz").read_text())
                for k in ["obstacle_soft_inflation", "ceiling_height", "global_costmap"]:
                    for item in cfg["Visualization Manager"]["Displays"]:
                        item.update(Enabled=item["Name"] == k, Value=item["Name"] == k)
                    file = C.parents[1] / "work" / (k + ".rviz")
                    file.parent.mkdir(exist_ok=True)
                    file.write_text(yaml.safe_dump(cfg))
                    env = dict(
                        os.environ, LD_PRELOAD="/opt/ros/humble/lib/libgrid_map_rviz_plugin.so"
                    )
                    sub = sp.Popen(["rviz2", "-d", str(file)], env=env, stdout=f, stderr=f)
                    try:
                        shot(k)
                    finally:
                        sub.send_signal(signal.SIGINT)
                        sub.wait(12)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(18)
            n.destroy_node()


if __name__ == "__main__":
    rclpy.init()
    for profile in ["baseline", "optimized"]:
        check(profile, "--gui" in sys.argv)
    rclpy.shutdown()
