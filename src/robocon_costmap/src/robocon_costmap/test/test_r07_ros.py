"""真实尺寸下的晚订阅、坏帧隔离、全零换图及恢复。"""
import tempfile
from pathlib import Path
import numpy as np
from test_ros import rclpy, QoSProfile, DurabilityPolicy, GridMap, launch, wait, message
from nav_msgs.msg import OccupancyGrid


def check(folder):
    rclpy.init()
    n = rclpy.create_node('check_inflation')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    log = folder/'recovery.log'
    try:
        with launch(log, 'view:=inflation', 'mode:=external', 'debug:=false'):
            pub = n.create_publisher(GridMap,'/robocon/elevation_map',qos)
            wait(n, lambda: pub.get_subscription_count()==1)
            m = message(str(Path(__file__).resolve().parents[1]/'maps/elevation.yaml'))
            m.header.stamp.sec = 1
            pub.publish(m)
            wait(n, lambda: 'R07 covered=' in log.read_text())
            assert not n.count_publishers('/robocon/r07/debug')
            raw, view = [], []
            n.create_subscription(GridMap,'/robocon/r07/global_costmap_raw',raw.append,qos)
            n.create_subscription(OccupancyGrid,'/robocon/r07/global_costmap',view.append,qos)
            wait(n, lambda: raw and view)
            assert raw[0].header == view[0].header == m.header
            m.header.frame_id = 'odom'
            m.header.stamp.sec = 2
            pub.publish(m)
            wait(n, lambda: 'R07 rejected frame' in log.read_text())
            m.header.frame_id = 'map'
            m.header.stamp.sec = 3
            np.asarray(m.data[-1].data).fill(0.)
            pub.publish(m)
            wait(n, lambda: len(raw)>=2 and len(view)>=2)
            assert raw[1].header == view[1].header == m.header
            assert set(raw[1].data[0].data) == {0,253,254}
            assert set(view[1].data) == {0,99,100}
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as folder:
        check(Path(folder))
