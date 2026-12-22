"""仅用于独立仿真域。检查里程计位移及 TF，结束后发零速。"""

import time, rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan, Imu
from rclpy.qos import qos_profile_sensor_data as qos

rclpy.init()
n = rclpy.create_node("diff_check")
p = n.create_publisher(Twist, "/cmd_vel", 10)
data = []
tf = set()
counts = []
n.create_subscription(Odometry, "/odom", lambda m: data.append(m.pose.pose.position.x), qos)
n.create_subscription(
    TFMessage,
    "/tf",
    lambda m: tf.update((t.header.frame_id, t.child_frame_id) for t in m.transforms),
    qos,
)
for typ, topic in [(LaserScan, "/scan"), (Imu, "/imu")]:
    n.create_subscription(typ, topic, lambda m: counts.append(type(m).__name__), qos)


def drive(v, seconds):
    start = time.monotonic()
    msg = Twist()
    msg.linear.x = v
    while time.monotonic() - start < seconds:
        p.publish(msg)
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.01)


drive(0.0, 1)
assert data and p.get_subscription_count() == 1
try:
    drive(0.15, 2)
finally:
    drive(0.0, 0.4)
print("odom", len(data), data[0], data[-1], "tf", tf, "sensors", set(counts))
assert data[-1] - data[0] > 0.05 and ("odom", "base_footprint") in tf and len(set(counts)) == 2
n.destroy_node()
rclpy.shutdown()
