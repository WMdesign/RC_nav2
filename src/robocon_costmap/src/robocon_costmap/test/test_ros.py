import os
import signal
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path
import sys
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from grid_map_msgs.msg import GridMap

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from static_map import message

layers = ['terrain_elevation', 'step_height', 'slope_deg', 'roughness',
          'traversability_step', 'traversability_slope', 'traversability_roughness',
          'traversability']


@contextmanager
def launch(log, *args):
    with log.open('w') as f:
        proc = subprocess.Popen(['ros2', 'launch', 'robocon_costmap', 'map.launch.py',
                                 'rviz:=false', *args], stdout=f, stderr=f, start_new_session=True)
        try:
            yield
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=12)
            print(log.read_text())


def wait(node, condition, timeout=40):
    end = time.monotonic()+timeout
    while not condition():
        assert time.monotonic() < end, 'ROS timeout'
        rclpy.spin_once(node, timeout_sec=.1)


def test_chain(tmp_path):
    rclpy.init()
    n = rclpy.create_node('check_map')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    log = tmp_path/'launch.log'
    try:
        with launch(log, 'mode:=demo', 'input_layer:=elevation', 'output_topic:=/test/demo'):
            wait(n, lambda: 'core_ms=' in log.read_text())
            # 等待计算完成后再创建订阅，验证两端的历史缓存。
            src, dst = [], []
            s1 = n.create_subscription(GridMap, '/robocon/elevation_map', src.append, qos)
            s2 = n.create_subscription(GridMap, '/test/demo', dst.append, qos)
            wait(n, lambda: src and dst)
            assert dst[0].header == src[0].header
            assert dst[0].layers == src[0].layers + layers
            assert dst[0].data[-8].data.tobytes() == src[0].data[0].data.tobytes()
            n.destroy_subscription(s1)
            n.destroy_subscription(s2)
    finally:
        n.destroy_node()
        rclpy.shutdown()


def external(tmp_path):
    rclpy.init()
    n = rclpy.create_node('check_external')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    log = tmp_path/'external.log'
    try:
        with launch(log, 'mode:=external', 'qos:=sensor', 'input_topic:=/test/in',
                    'output_topic:=/test/out'):
            pub = n.create_publisher(GridMap, '/test/in', qos_profile_sensor_data)
            received = []
            n.create_subscription(GridMap, '/test/out', received.append, qos)
            wait(n, lambda: pub.get_subscription_count() == 1 and n.count_publishers("/test/out") == 1)
            assert n.count_publishers('/test/in') == 1
            msg = message('')
            msg.layers[1] = 'ground_elevation'
            # 模拟传感器连续送帧，best effort 在发现阶段允许丢包。
            for _ in range(200):
                if "missing surface_elevation" in log.read_text():
                    break
                pub.publish(msg)
                rclpy.spin_once(n, timeout_sec=.2)
            wait(n, lambda: 'missing surface_elevation, available: elevation ground_elevation'
                 in log.read_text())
            assert not received
            msg.layers[1] = 'surface_elevation'
            for i in range(2):
                pub.publish(msg)
                wait(n, lambda: len(received) > i)
            assert len(received) == 2
            assert received[0].layers == msg.layers + layers
            assert [a.data.tobytes() for a in received[0].data] == [
                a.data.tobytes() for a in received[1].data]
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    import tempfile
    with tempfile.TemporaryDirectory() as folder:
        if len(sys.argv) > 1:
            external(Path(folder))
        else:
            test_chain(Path(folder))
            subprocess.run([sys.executable, __file__, 'external'],check=True)
