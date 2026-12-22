"""在外部模式发送两种地形，中途拒绝坏几何和缺层，验证恢复帧。"""
from pathlib import Path
import tempfile
import numpy as np
from nav_msgs.msg import OccupancyGrid
from test_ros import (rclpy, QoSProfile, DurabilityPolicy, GridMap, launch, wait, message)

def check(folder):
    rclpy.init()
    n = rclpy.create_node('check_cost_changes')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    log = folder/'change.log'
    try:
        with launch(log, 'mode:=external', 'input_topic:=/check/in',
                    'output_topic:=/check/t', 'raw_topic:=/check/c', 'cost_topic:=/check/v'):
            pub = n.create_publisher(GridMap, '/check/in', qos)
            t, c, v = [], [], []
            for topic, cls, data in [('t',GridMap,t), ('c',GridMap,c), ('v',OccupancyGrid,v)]:
                n.create_subscription(cls,'/check/'+topic,data.append,qos)
            wait(n, lambda: pub.get_subscription_count() == 1)
            m = message('')
            z = np.asarray(m.data[1].data)
            z.fill(0)
            def send(stamp, error=None):
                m.header.stamp.sec = stamp
                pub.publish(m)
                if error:
                    wait(n, lambda: error in log.read_text())
                    return
                wait(n, lambda: t and c and v)
                assert all(len(a)==1 and a[0].header==m.header for a in (t,c,v))
                return t.pop(), c.pop(), v.pop()
            _, c1, v1 = send(1)
            assert not any(c1.data[0].data) and not any(v1.data)
            z[501] = .3
            _, c2, v2 = send(2)
            assert max(c2.data[0].data)>0 and max(v2.data)>0
            m.info.pose.orientation.x = .1
            send(3,'unsupported GridMap pose')
            m.info.pose.orientation.x = 0.
            m.info.length_x += .01
            send(4,'invalid geometry')
            m.info.length_x -= .01
            m.layers[1]='other'
            send(5,'missing surface_elevation')
            m.layers[1]='surface_elevation'
            z.fill(np.nan)
            _, c3, v3 = send(6)
            assert set(c3.data[0].data)=={255} and set(v3.data)=={-1}
            assert log.read_text().count('cost_ms=') == 3
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as folder:
        check(Path(folder))
