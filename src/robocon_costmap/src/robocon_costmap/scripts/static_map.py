#!/usr/bin/env python3
"""使用格心采样 CSV 或独立合成面，一次发布，保留历史深度 1。"""
from array import array
from pathlib import Path
import numpy as np
import yaml
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from grid_map_msgs.msg import GridMap
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


def load(path):
    if not path:
        y, x = np.mgrid[:66, :160]
        z = np.clip((x-30)*.008, 0, .2) + .15*(x >= 90)
        z[:, 120:] += .035*(-1.)**(x[:, 120:]+y[:, 120:])
        z[20:35, 65:75] = np.nan
        return 'map', .05, [0., 0.], {'elevation': z}
    path = Path(path)
    m = yaml.safe_load(path.read_text())
    shape = m['height'], m['width']
    r = float(m['resolution'])
    length = np.array(shape[::-1])*r
    if not (m['schema_version'] == 1 and m['unknown'] == 'nan' and
            r > 0 and np.isfinite(r) and min(shape) > 0 and
            np.allclose(length, m['length'], rtol=0) and
            np.allclose(m['origin'] + length/2, m['center'], rtol=0)):
        raise ValueError('invalid elevation metadata')
    data = {}
    for name, filename in m['layers'].items():
        z = np.loadtxt(path.parent/filename, delimiter=',', dtype=np.float32, ndmin=2)
        if z.shape != shape or np.isinf(z).any():
            raise ValueError(f'invalid layer {name}')
        data[name] = z
    return m['frame_id'], r, m['center'], data


def message(path):
    frame, r, center, data = load(path)
    # 仅本包已核验的数据采用此别名，外部输入不进行猜测或回退。
    if 'surface_elevation' not in data:
        data['surface_elevation'] = data['elevation']
    ny, nx = data['surface_elevation'].shape
    msg = GridMap()
    msg.header.frame_id = frame
    g = msg.info
    g.resolution, g.length_x, g.length_y = r, nx*r, ny*r
    g.pose.position.x, g.pose.position.y = center
    g.pose.orientation.w = 1.
    msg.basic_layers = ['surface_elevation']
    for name, z in data.items():
        a = Float32MultiArray()
        a.layout.dim = [MultiArrayDimension(label='column_index', size=ny, stride=nx*ny),
                        MultiArrayDimension(label='row_index', size=nx, stride=nx)]
        # CSV 的行/列沿 +Y/+X。GridMap 列主序，第一格位于 +X/+Y 端。
        a.data = array('f', z[::-1, ::-1].astype(np.float32).tobytes())
        msg.layers.append(name)
        msg.data.append(a)
    return msg


def main():
    rclpy.init()
    n = rclpy.create_node('static_map')
    msg = message(n.declare_parameter('map_yaml', '').value)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = n.create_publisher(GridMap, n.declare_parameter(
        'topic', '/robocon/elevation_map').value, qos)
    msg.header.stamp = n.get_clock().now().to_msg()
    pub.publish(msg)
    n.get_logger().info(f'published {msg.header.frame_id} {msg.layers}')
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
