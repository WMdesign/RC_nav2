#!/usr/bin/env python3
import math
import os
import yaml
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker, MarkerArray
from nav2_msgs.action import NavigateToPose
from ament_index_python.packages import get_package_share_directory


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def catmull_rom_chain(points, samples_per_seg=25):
    pts = np.asarray(points, dtype=float)
    p_start = 2.0 * pts[0] - pts[1]
    p_end = 2.0 * pts[-1] - pts[-2]
    ext = np.vstack([p_start, pts, p_end])

    curve = []
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        for j in range(samples_per_seg):
            t = j / float(samples_per_seg)
            t2 = t * t
            t3 = t2 * t
            pt = 0.5 * (
                (2.0 * p1)
                + (-p0 + p2) * t
                + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
                + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3
            )
            curve.append(pt)
    curve.append(pts[-1])
    return np.asarray(curve)


class SlalomRunner(Node):
    def __init__(self):
        super().__init__('slalom_runner')

        self.declare_parameter('mode', 'preview')          # preview | run
        self.declare_parameter('direction', 'forward')     # forward (A->B) | reverse (B->A)
        self.declare_parameter('lateral_offset', 0.39)     # 绕桩侧向偏移(m)，增大安全余量
        self.declare_parameter('lookahead_dist', 0.22)     # 缩短前瞻距离，防止S弯内切抄近道
        self.declare_parameter('max_vx', 0.35)             # 直线段最大线速度(m/s)
        self.declare_parameter('min_vx', 0.12)             # 急弯段最小线速度(m/s)

        self.mode = self.get_parameter('mode').value
        self.direction = self.get_parameter('direction').value
        self.offset = float(self.get_parameter('lateral_offset').value)
        self.ld = float(self.get_parameter('lookahead_dist').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.min_vx = float(self.get_parameter('min_vx').value)

        self.poles, self.entry_a, self.entry_b = self.load_field_slalom()
        self.waypoints = self.build_control_points()
        self.spline = catmull_rom_chain(self.waypoints, samples_per_seg=25)
        self.headings, self.curvatures = self.compute_geometry(self.spline)

        min_clear, min_pt = self.evaluate_clearance(self.spline, self.headings)
        self.get_logger().info(
            f'绕桩样条生成完成 | 方向: {self.direction} | 点数: {len(self.spline)} | '
            f'矩形车身(0.60x0.34m)最小柱间隙: {min_clear * 100:.1f} cm @ ({min_pt[0]:.2f}, {min_pt[1]:.2f})'
        )

        self.path_pub = self.create_publisher(Path, '/slalom_path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/slalom_markers', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        self.pose = None
        self.state = 'PREVIEW' if self.mode == 'preview' else 'INIT'
        self.closest_idx = 0
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_sent = False
        self.nav_goal_handle = None
        self.handover_time = None
        self.run_min_clear = 999.0
        self.start_time = None

        # 卡死检测状态
        self.last_check_time = None
        self.last_check_pos = None
        self.last_check_yaw = 0.0
        self.log_tick = 0
        self.recover_end_time = None
        self.recover_wz = 0.0

        self.viz_timer = self.create_timer(1.0, self.publish_visuals)
        self.ctrl_timer = self.create_timer(0.05, self.control_loop)

    def load_field_slalom(self):
        pkg_share = get_package_share_directory('robocon_nav')
        cfg_path = os.path.join(pkg_share, 'config', 'field_config.yaml')
        with open(cfg_path, 'r') as f:
            cfg = yaml.safe_load(f)
        slalom = cfg['obstacles']['slalom']
        poles = [(s['cx'], s['cy'], s.get('r', 0.055)) for s in slalom['shapes']]
        return poles, slalom['entry_a'], slalom['entry_b']

    def build_control_points(self):
        d = self.offset
        pts = [
            [2.55, -2.00],            # 入桩预备点
            [2.92, -1.80],            # entry_a (压过地面圆1)
            [3.18, -2.00 + d],        # 柱1(3.3,-2.0) 北侧入弯波峰
            [3.42, -2.00 + d],        # 柱1(3.3,-2.0) 北侧出弯波峰（车身拉平过柱）
            [3.75, -2.00],            # 柱1-2 间隙正中点
            [4.08, -2.00 - d],        # 柱2(4.2,-2.0) 南侧入弯波峰
            [4.32, -2.00 - d],        # 柱2(4.2,-2.0) 南侧出弯波峰（车身拉平过柱）
            [4.65, -2.00],            # 柱2-3 间隙正中点
            [4.98, -2.00 + d],        # 柱3(5.1,-2.0) 北侧入弯波峰
            [5.22, -2.00 + d],        # 柱3(5.1,-2.0) 北侧出弯波峰（车身拉平过柱）
            [5.55, -2.00],            # 柱3-4 间隙正中点
            [6.10, -2.00 - d * 1.12], # 拐角柱4(6.0,-2.0) 南侧圆弧点
            [6.00 + d * 1.12, -2.05], # 拐角柱4(6.0,-2.0) 东侧圆弧点 (覆盖地面圆2)
            [6.00, -1.55],            # 柱4-5 间隙正中点
            [6.00 - d, -1.22],        # 柱5(6.0,-1.1) 西侧入弯波峰
            [6.00 - d, -0.98],        # 柱5(6.0,-1.1) 西侧出弯波峰
            [6.00, -0.65],            # 柱5-6 间隙正中点
            [6.00 + d, -0.32],        # 柱6(6.0,-0.2) 东侧入弯波峰
            [6.00 + d, -0.08],        # 柱6(6.0,-0.2) 东侧出弯波峰
            [6.15, 0.25],             # entry_b (地面圆3)
            [6.15, 0.48],             # 出桩拉直点
        ]
        if self.direction == 'reverse':
            pts = pts[::-1]
        return pts

    def compute_geometry(self, pts):
        headings = []
        for i in range(len(pts)):
            if i < len(pts) - 1:
                dx = pts[i + 1][0] - pts[i][0]
                dy = pts[i + 1][1] - pts[i][1]
            else:
                dx = pts[i][0] - pts[i - 1][0]
                dy = pts[i][1] - pts[i - 1][1]
            headings.append(math.atan2(dy, dx))

        curvatures = []
        for i in range(len(pts)):
            i_prev = max(0, i - 2)
            i_next = min(len(pts) - 1, i + 2)
            ds = math.hypot(pts[i_next][0] - pts[i_prev][0], pts[i_next][1] - pts[i_prev][1])
            if ds < 1e-4:
                curvatures.append(0.0)
            else:
                dyaw = normalize_angle(headings[i_next] - headings[i_prev])
                curvatures.append(dyaw / ds)
        return headings, curvatures

    def rect_pole_clearance(self, rx, ry, ryaw):
        half_l, half_w = 0.30, 0.17
        c, s = math.cos(-ryaw), math.sin(-ryaw)
        min_d = 999.0
        for px, py, pr in self.poles:
            dx, dy = px - rx, ry - ry
            dy = py - ry
            bx = c * dx - s * dy
            by = s * dx + c * dy
            qx = max(abs(bx) - half_l, 0.0)
            qy = max(abs(by) - half_w, 0.0)
            dist = math.hypot(qx, qy) - pr
            if dist < min_d:
                min_d = dist
        return min_d

    def evaluate_clearance(self, pts, headings):
        min_clear = 999.0
        min_pt = pts[0]
        for (x, y), yaw in zip(pts, headings):
            d = self.rect_pole_clearance(x, y, yaw)
            if d < min_clear:
                min_clear = d
                min_pt = (x, y)
        return min_clear, min_pt

    def publish_visuals(self):
        now = self.get_clock().now().to_msg()
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = now
        for (x, y), yaw in zip(self.spline, self.headings):
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.03
            qx, qy, qz, qw = quat_from_yaw(yaw)
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            path_msg.poses.append(ps)
        self.path_pub.publish(path_msg)

        markers = MarkerArray()
        for idx, (wx, wy) in enumerate(self.waypoints):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'slalom_waypoints'
            m.id = idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(wx)
            m.pose.position.y = float(wy)
            m.pose.position.z = 0.08
            m.scale.x = 0.10
            m.scale.y = 0.10
            m.scale.z = 0.10
            m.color.a = 0.9
            m.color.r = 1.0 if idx in (0, len(self.waypoints) - 1) else 0.1
            m.color.g = 0.6 if idx in (0, len(self.waypoints) - 1) else 0.8
            m.color.b = 0.1 if idx in (0, len(self.waypoints) - 1) else 1.0
            markers.markers.append(m)
        self.marker_pub.publish(markers)

    def odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.pose = (x, y, yaw)

    def send_nav_goal(self, x, y, yaw):
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info('等待 Nav2 navigate_to_pose 服务上线...')
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_from_yaw(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.goal_sent = True
        self.get_logger().info(f'发送 Nav2 转场目标至绕桩入口: ({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.1f}°)')
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.nav_goal_response_cb)

    def nav_goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Nav2 拒绝了入口导航目标！')
            self.goal_sent = False
            return
        self.nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_result_cb)

    def nav_result_cb(self, future):
        if self.state == 'INIT':
            self.get_logger().info('已抵达绕桩入口区，切换到入桩航向精对准...')
            self.state = 'ALIGN_ENTRY'

    def stop_robot(self):
        if rclpy.ok():
            self.cmd_pub.publish(Twist())

    def control_loop(self):
        if self.mode == 'preview' or self.pose is None:
            return

        now = self.get_clock().now()
        rx, ry, ryaw = self.pose

        if self.state == 'INIT':
            sx, sy = self.spline[0]
            syaw = self.headings[0]
            dist_to_entry = math.hypot(sx - rx, sy - ry)

            if not self.goal_sent:
                if dist_to_entry < 0.18:
                    self.get_logger().info('当前已在绕桩入口范围内，跳过 Nav2，直接进入航向精对准...')
                    self.state = 'ALIGN_ENTRY'
                else:
                    self.send_nav_goal(sx, sy, syaw)
            elif self.nav_goal_handle is not None and dist_to_entry < 0.18:
                self.nav_goal_handle.cancel_goal_async()
                self.stop_robot()
                self.handover_time = rclpy.time.Time(
                    nanoseconds=now.nanoseconds + int(0.35 * 1e9),
                    clock_type=now.clock_type
                )
                self.get_logger().info('已进入入口 18cm 范围，取消 Nav2 并主动接管控制权...')
                self.state = 'WAIT_NAV_CANCEL'
            return

        if self.state == 'WAIT_NAV_CANCEL':
            if (now - self.handover_time).nanoseconds >= 0:
                self.state = 'ALIGN_ENTRY'
            return

        if self.state == 'ALIGN_ENTRY':
            target_yaw = self.headings[0]
            err = normalize_angle(target_yaw - ryaw)
            if abs(err) < math.radians(3.0):
                self.stop_robot()
                self.closest_idx = 0
                self.start_time = now
                self.last_check_time = now
                self.last_check_pos = (rx, ry)
                self.last_check_yaw = ryaw
                self.get_logger().info('入桩航向对准完成，开始 S 型样条闭环绕桩！')
                self.state = 'SLALOM_TRACKING'
                return
            cmd = Twist()
            cmd.angular.z = max(-0.6, min(0.6, 1.8 * err))
            if abs(cmd.angular.z) < 0.15:
                cmd.angular.z = math.copysign(0.15, err)
            self.cmd_pub.publish(cmd)
            return

        if self.state == 'RECOVER':
            if (now - self.recover_end_time).nanoseconds >= 0:
                self.stop_robot()
                self.last_check_time = now
                self.last_check_pos = (rx, ry)
                self.last_check_yaw = ryaw
                self.closest_idx = max(0, self.closest_idx - 15)
                self.state = 'SLALOM_TRACKING'
                return
            cmd = Twist()
            cmd.linear.x = -0.08
            cmd.angular.z = math.copysign(0.45, self.recover_wz)
            self.cmd_pub.publish(cmd)
            return

        if self.state == 'SLALOM_TRACKING':
            cur_clear = self.rect_pole_clearance(rx, ry, ryaw)
            if cur_clear < self.run_min_clear:
                self.run_min_clear = cur_clear

            # 终点判定
            gx, gy = self.spline[-1]
            if self.closest_idx > len(self.spline) - 15 and math.hypot(gx - rx, gy - ry) < 0.10:
                self.stop_robot()
                dt = (now - self.start_time).nanoseconds * 1e-9
                self.get_logger().info(
                    f'绕桩通关成功！耗时: {dt:.2f} s | 实跑最小柱间隙: {self.run_min_clear * 100:.1f} cm'
                )
                self.state = 'DONE'
                return

            # 卡死检测：连续 1.2s 位移不足 2.5cm 则轻退脱困
            if (now - self.last_check_time).nanoseconds * 1e-9 >= 2.0:
                moved = math.hypot(rx - self.last_check_pos[0], ry - self.last_check_pos[1])
                yaw_moved = abs(normalize_angle(ryaw - self.last_check_yaw))
                if moved < 0.03 and yaw_moved < math.radians(10.0):
                    nearest = min(self.poles, key=lambda p: math.hypot(p[0] - rx, p[1] - ry))
                    local_py = math.sin(-ryaw) * (nearest[0] - rx) + math.cos(-ryaw) * (nearest[1] - ry)
                    self.recover_wz = -0.35 if local_py > 0 else 0.35
                    self.get_logger().warn('检测到柱间阻滞，执行转向轻退脱困...')
                    self.recover_end_time = rclpy.time.Time(
                        nanoseconds=now.nanoseconds + int(0.65 * 1e9),
                        clock_type=now.clock_type
                    )
                    self.state = 'RECOVER'
                    return
                self.last_check_time = now
                self.last_check_pos = (rx, ry)
                self.last_check_yaw = ryaw

            search_end = min(len(self.spline), self.closest_idx + 12)
            dists = [
                math.hypot(self.spline[i][0] - rx, self.spline[i][1] - ry)
                for i in range(self.closest_idx, search_end)
            ]
            self.closest_idx += int(np.argmin(dists))

            # Stanley 路径跟踪：直接消除横向偏差 e_ct + 切线姿态对齐（杜绝内切和车尾扫柱）
            cx, cy = self.spline[self.closest_idx]
            ref_idx = min(len(self.spline) - 1, self.closest_idx + 3)
            path_yaw = self.headings[ref_idx]

            # 横向误差 e_ct（路径在车体左侧为正）
            err_x, err_y = cx - rx, cy - ry
            e_ct = -math.sin(path_yaw) * err_x + math.cos(path_yaw) * err_y
            e_yaw = normalize_angle(path_yaw - ryaw)
            k_ff = self.curvatures[self.closest_idx]

            align_factor = max(0.20, math.cos(e_yaw))
            vx = (self.max_vx * align_factor) / (1.0 + 0.8 * abs(k_ff))
            vx = max(self.min_vx, min(self.max_vx, vx))

            stanley_steer = e_yaw + math.atan2(1.5 * e_ct, max(vx, 0.20))
            wz = 0.85 * vx * k_ff + 1.4 * stanley_steer
            wz = max(-1.0, min(1.0, wz))

            cmd = Twist()
            cmd.linear.x = float(vx)
            cmd.linear.y = 0.0
            cmd.angular.z = float(wz)
            self.cmd_pub.publish(cmd)

            self.log_tick += 1
            if self.log_tick % 20 == 0:
                self.get_logger().info(
                    f'idx={self.closest_idx}/{len(self.spline)-1} | pos=({rx:.2f},{ry:.2f}) | '
                    f'e_ct={e_ct*100:.1f}cm e_yaw={math.degrees(e_yaw):.1f}° | '
                    f'vx={vx:.2f} wz={wz:.2f} | clear={cur_clear*100:.1f}cm'
                )


def main():
    rclpy.init()
    node = SlalomRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
