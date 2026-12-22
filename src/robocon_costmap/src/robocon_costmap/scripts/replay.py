"""用真实节点串行重放。按时间戳配对六路消息，最后一帧保存无损图层。"""

from pathlib import Path
import numpy as np, time, subprocess as sp, signal, os, re, sys, csv
from sample_field import read, C
from static_map import message
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import OccupancyGrid


def replay(folder, out, cfg, count=1, warm=0):
    out.mkdir(exist_ok=True, parents=True)
    m = message(folder / "elevation.yaml")
    n = rclpy.create_node("r07_measure")
    p = read(C / "config/baseline.yaml")["traversability_node"]["ros__parameters"]
    p.update(r07_enabled=True, r07_field=str((folder / "field.yaml").resolve()), **cfg)
    q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = n.create_publisher(GridMap, p["input_topic"], q)
    got = {}

    def receive(i, m):
        got[i] = (time.perf_counter_ns(), m)

    for i, key in enumerate(
        [
            "traversability_map",
            "global_costmap_raw",
            "global_costmap",
            "r07/global_costmap_raw",
            "r07/global_costmap",
            "r07/debug",
        ]
    ):
        n.create_subscription(
            OccupancyGrid if i in (2, 4) else GridMap,
            "/robocon/" + key,
            lambda msg, i=i: receive(i, msg),
            q,
        )
    cmd = [
        os.environ.get(
            "R07_NODE",
            str(C.parents[1] / "install/robocon_costmap/lib/robocon_costmap/traversability_node"),
        ),
        "--ros-args",
    ]
    for k, v in p.items():
        cmd.extend(["-p", k + ":=" + str(v)])
    start = time.monotonic()

    def wait(predicate):
        until = time.monotonic() + 24
        while not predicate():
            if proc.poll() != None or time.monotonic() > until:
                raise RuntimeError(log.read_text()[-1300:])
            rclpy.spin_once(n, timeout_sec=0.03)

    log = out / "node.log"
    times = []
    with log.open("w") as f:
        proc = sp.Popen(cmd, stdout=f, stderr=f)
        try:
            wait(lambda: pub.get_subscription_count() == 1)
            for j in range(warm + count):
                got.clear()
                m.header.stamp = n.get_clock().now().to_msg()
                t = time.perf_counter_ns()
                pub.publish(m)
                wait(lambda: len(got) == 6)
                assert all(msg.header == m.header for _, msg in got.values())
                times.append([(got[i][0] - t) / 1e6 for i in range(6)])
            wait(lambda: log.read_text().count("cost_ms=") >= warm + count)
            rss = int(
                re.search(r"VmHWM:\s+(\d+)", Path("/proc/%s/status" % proc.pid).read_text())[1]
            )
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(10)
            n.destroy_node()
    h, w = got[4][1].info.height, got[4][1].info.width
    a = {}
    for msg in (got[0][1], got[5][1], got[3][1]):
        for k, b in zip(msg.layers, msg.data):
            v = np.asarray(b.data).reshape(h, w)[::-1, ::-1]
            if k in a:
                assert np.array_equal(v, a[k], equal_nan=True)
            a[k] = v
    a["display"] = np.asarray(got[4][1].data).reshape(h, w)
    np.savez_compressed(out / "layers.npz", **a)
    core = np.array(
        [float(s.split(",")[-1]) for s in re.findall(r"unknown=\d+ ms=([0-9.,]+)", log.read_text())]
    )
    allms = np.max(times, axis=1)
    np.savetxt(
        out / "frames.csv",
        np.c_[np.arange(-warm, count), core, times, allms],
        delimiter=",",
        header="frame,core_ms,features,r06raw,r06view,r07raw,r07view,debug,all_ms",
        comments="",
    )

    def stats(x):
        x = x[warm:]
        return [round(v, 4) for v in (np.mean(x), *np.percentile(x, [50, 95]), max(x))]

    result = [w, h, int((a["global_costmap"] == 255).sum()), rss, *stats(core), *stats(allms)]
    print(out.name, result, flush=True)
    return a, result


if __name__ == "__main__":
    rclpy.init()
    f = Path(sys.argv[1])
    replay(f, f, read(C / "config/r07_baseline.yaml"))
    rclpy.shutdown()
