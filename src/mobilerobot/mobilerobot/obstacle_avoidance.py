#!/usr/bin/env python3
"""
Node đi tới đích kết hợp né vật cản bằng 2D LiDAR — Thuật toán Bug-0.

Tên thuật toán: Bug-0 (Go-to-Goal + Boundary/Wall-Following có khóa hướng né)

Ý tưởng cốt lõi:
  1. Bình thường (GO_TO_GOAL): đi thẳng về phía đích /goal_pose như go_to_goal.
  2. Gặp vật cản phía trước (d_front < safe_distance):
       - Chuyển sang AVOID_OBSTACLE.
       - SO SÁNH d_left vs d_right MỘT LẦN DUY NHẤT rồi KHÓA hướng né (avoid_dir):
           + avoid_dir = +1.0 -> rẽ TRÁI, bám biên vật cản bên PHẢI.
           + avoid_dir = -1.0 -> rẽ PHẢI, bám biên vật cản bên TRÁI.
         (Khóa hướng giúp robot KHÔNG bị dao động lắc trái/phải trước vật cản đối xứng
          như hộp đỏ tại (1.5, 0.0) trong sim_world.sdf.)
  3. Khi đang né (AVOID_OBSTACLE):
       - Nếu phía trước hoặc góc mũi phía vật cản còn gần: đứng yên xoay theo avoid_dir.
       - Nếu phía trước thoáng: vừa tiến vừa điều chỉnh giữ khoảng cách bên hông ≈ wall_distance.
         Nếu vừa vượt qua góc vật cản (d_side tăng đột ngột), ôm cong nhẹ vào trong để bám biên.
  4. Điều kiện rời biên (Leave Condition):
       - Khi phía trước thoáng (>= clear_distance) VÀ hướng thẳng về đích thoáng
         (d_goal_dir >= min(ρ, goal_clear_distance)) VÀ |α| < 100° -> quay lại GO_TO_GOAL.
  5. Khi tới vị trí đích (ρ <= dist_tolerance):
       - Xoay khớp hướng mũi tên đích (ALIGN_FINAL_YAW) rồi dừng (IDLE).

Chạy thử:
  ros2 run mobilerobot obstacle_avoidance --ros-args -p use_sim_time:=true
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def normalize_angle(angle: float) -> float:
    """Đưa góc (rad) về khoảng [-π, π] để luôn chọn hướng xoay ngắn nhất."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Chuyển quaternion đầy đủ sang góc yaw (quay quanh trục Z)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class ObstacleAvoidanceNode(Node):
    def __init__(self) -> None:
        super().__init__('obstacle_avoidance')

        # ---------------- Khai báo tham số ROS 2 ----------------
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')

        # Hệ số điều khiển P cho phần Go-to-Goal
        self.declare_parameter('k_rho', 0.6)
        self.declare_parameter('k_alpha', 1.5)
        self.declare_parameter('k_theta', 1.5)

        # Giới hạn vận tốc
        self.declare_parameter('max_linear_speed', 0.20)    # m/s (khi đi tới đích)
        self.declare_parameter('max_angular_speed', 1.0)    # rad/s
        self.declare_parameter('avoid_linear_speed', 0.15)  # m/s (khi bám biên né vật cản)
        self.declare_parameter('avoid_turn_speed', 0.65)    # rad/s (tốc độ xoay khi né)

        # Ngưỡng dung sai đích
        self.declare_parameter('dist_tolerance', 0.05)      # m
        self.declare_parameter('yaw_tolerance', 0.05)       # rad (~2.9°)
        self.declare_parameter('align_final_yaw', True)

        # Ngưỡng khoảng cách LiDAR (bán kính robot ~0.25 m)
        self.declare_parameter('safe_distance', 0.50)       # m: < ngưỡng này thì bắt đầu né
        self.declare_parameter('clear_distance', 0.60)      # m: hysteresis thoáng phía trước
        self.declare_parameter('wall_distance', 0.45)       # m: khoảng cách bám biên mục tiêu
        self.declare_parameter('goal_clear_distance', 0.70) # m: hướng đích phải thoáng mới rời biên
        self.declare_parameter('emergency_distance', 0.28)  # m: quá sát góc -> dừng tiến, xoay ngay

        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.k_rho = float(self.get_parameter('k_rho').value)
        self.k_alpha = float(self.get_parameter('k_alpha').value)
        self.k_theta = float(self.get_parameter('k_theta').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.avoid_v = float(self.get_parameter('avoid_linear_speed').value)
        self.avoid_w = float(self.get_parameter('avoid_turn_speed').value)
        self.dist_tol = float(self.get_parameter('dist_tolerance').value)
        self.yaw_tol = float(self.get_parameter('yaw_tolerance').value)
        self.align_final_yaw = bool(self.get_parameter('align_final_yaw').value)

        self.safe_dist = float(self.get_parameter('safe_distance').value)
        self.clear_dist = float(self.get_parameter('clear_distance').value)
        self.wall_dist = float(self.get_parameter('wall_distance').value)
        self.goal_clear_dist = float(self.get_parameter('goal_clear_distance').value)
        self.emergency_dist = float(self.get_parameter('emergency_distance').value)

        # ---------------- Trạng thái robot, LiDAR & đích ----------------
        self.has_odom = False
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.has_scan = False
        self.scan_rays: list[tuple[float, float]] = []
        self.range_max = 3.5

        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_theta = 0.0

        # Trạng thái: IDLE | GO_TO_GOAL | AVOID_OBSTACLE | ALIGN_FINAL_YAW
        self.state = 'IDLE'
        # Hướng né được khóa khi vào AVOID_OBSTACLE: +1.0 (rẽ trái) hoặc -1.0 (rẽ phải)
        self.avoid_dir = 1.0
        self.tick_count = 0

        # ---------------- Giao tiếp ROS 2 ----------------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        # Vòng điều khiển chạy 20 Hz
        self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f'obstacle_avoidance (Bug-0) sẵn sàng '
            f'(odom={self.odom_topic}, scan={self.scan_topic}, '
            f'safe={self.safe_dist:.2f} m, wall={self.wall_dist:.2f} m). '
            'Hãy dùng "2D Goal Pose" trên RViz2 để chọn điểm đích (kể cả phía sau vật cản).'
        )

    def _set_state(self, new_state: str) -> None:
        if new_state != self.state:
            self.get_logger().info(f'Chuyển trạng thái: {self.state} -> {new_state}')
            self.state = new_state

    def _publish_cmd(self, v: float, omega: float) -> None:
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = omega
        self.cmd_pub.publish(msg)

    def _finish_goal(self, rho: float, beta: float) -> None:
        self._publish_cmd(0.0, 0.0)
        self.get_logger().info(
            f'ĐÃ TỚI ĐÍCH! Hiện tại: x={self.x:+.3f} m, y={self.y:+.3f} m, '
            f'θ={math.degrees(self.theta):+.1f}° | '
            f'Sai số còn lại: ρ={rho:.3f} m, β={math.degrees(beta):+.1f}°'
        )
        self._set_state('IDLE')

    def odom_callback(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x = p.x
        self.y = p.y
        self.theta = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.has_odom = True

    def scan_callback(self, msg: LaserScan) -> None:
        """
        Lọc dữ liệu LiDAR (/scan):
          - Bỏ qua tia NaN hoặc nhỏ hơn range_min (nhiễu quá gần).
          - Thay tia inf hoặc > range_max bằng range_max (không gặp vật cản).
          - Lưu danh sách (góc_rad_trong_hệ_robot, khoảng_cách_m).
        """
        self.range_max = float(msg.range_max)
        rays: list[tuple[float, float]] = []
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or r < msg.range_min:
                continue
            dist = self.range_max if (math.isinf(r) or r > self.range_max) else float(r)
            angle = normalize_angle(msg.angle_min + i * msg.angle_increment)
            rays.append((angle, dist))

        self.scan_rays = rays
        self.has_scan = True

    def _sector_min(self, center_rad: float, half_width_rad: float) -> float:
        """Khoảng cách nhỏ nhất trong quạt góc [center - half_width, center + half_width]."""
        min_d = self.range_max
        for angle, dist in self.scan_rays:
            if abs(normalize_angle(angle - center_rad)) <= half_width_rad:
                if dist < min_d:
                    min_d = dist
        return min_d

    def goal_callback(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        self.goal_x = p.x
        self.goal_y = p.y
        self.goal_theta = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.tick_count = 0

        self.get_logger().info(
            f'Nhận đích mới (/goal_pose): '
            f'x_g={self.goal_x:+.3f} m, y_g={self.goal_y:+.3f} m, '
            f'θ_g={math.degrees(self.goal_theta):+.1f}°'
        )

        if not self.has_odom or not self.has_scan:
            self.get_logger().warn('Chưa đủ dữ liệu /odom hoặc /scan, tạm chờ.')
            self._set_state('GO_TO_GOAL')
            return

        rho = math.hypot(self.goal_x - self.x, self.goal_y - self.y)
        if rho > self.dist_tol:
            self._set_state('GO_TO_GOAL')
        elif self.align_final_yaw:
            self._set_state('ALIGN_FINAL_YAW')
        else:
            beta = normalize_angle(self.goal_theta - self.theta)
            self._finish_goal(rho, beta)

    def _compute_avoid_cmd(
        self, d_front: float, d_side: float, d_corner: float
    ) -> tuple[float, float]:
        """Tính (v, ω) để bám biên vật cản theo hướng avoid_dir đã khóa."""
        # 1. Phía trước còn bị chắn hoặc góc mũi phía vật cản quá sát -> dừng tiến, xoay né
        if d_front < self.clear_dist or d_corner < self.emergency_dist:
            return 0.0, self.avoid_dir * self.avoid_w

        # 2. Phía trước đã thoáng -> vừa tiến vừa điều chỉnh giữ khoảng cách bên hông = wall_dist
        if d_side > self.wall_dist + 0.25:
            # Vừa đi qua góc vật cản (d_side tăng mạnh) -> ôm cong nhẹ về phía vật cản
            omega = -self.avoid_dir * 0.45
        else:
            # Sai số > 0 nghĩa là quá gần vật cản -> đẩy ra theo avoid_dir
            # Sai số < 0 nghĩa là hơi xa vật cản -> kéo nhẹ vào bám biên
            wall_error = self.wall_dist - d_side
            omega = clamp(self.avoid_dir * 1.8 * wall_error, -self.avoid_w, self.avoid_w)

        return self.avoid_v, omega

    def control_loop(self) -> None:
        # Không publish khi IDLE để tránh đè lên wheel_teleop
        if self.state == 'IDLE' or not self.has_odom or not self.has_scan:
            return

        # -------------------- TÍNH SAI SỐ TỚI ĐÍCH --------------------
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        rho = math.hypot(dx, dy)
        alpha = normalize_angle(math.atan2(dy, dx) - self.theta)
        beta = normalize_angle(self.goal_theta - self.theta)

        # -------------------- ĐO 4 QUẠT GÓC LIDAR --------------------
        d_front = self._sector_min(0.0, math.radians(35))
        d_left = self._sector_min(math.pi / 2.0, math.radians(45))
        d_right = self._sector_min(-math.pi / 2.0, math.radians(45))
        d_goal_dir = self._sector_min(alpha, math.radians(30))

        # Phía vật cản khi đang bám biên:
        # avoid_dir = +1 (rẽ trái) -> vật cản ở bên PHẢI (-70°, góc mũi -45°)
        # avoid_dir = -1 (rẽ phải) -> vật cản ở bên TRÁI (+70°, góc mũi +45°)
        d_side = self._sector_min(-self.avoid_dir * math.radians(70), math.radians(35))
        d_corner = self._sector_min(-self.avoid_dir * math.radians(45), math.radians(20))

        v = 0.0
        omega = 0.0

        if self.state == 'GO_TO_GOAL':
            if rho <= self.dist_tol:
                if self.align_final_yaw:
                    self._set_state('ALIGN_FINAL_YAW')
                else:
                    self._finish_goal(rho, beta)
                return

            # Gặp vật cản chắn trước mặt (và vật cản gần hơn đích)
            if d_front < self.safe_dist and d_front < rho:
                # Khóa hướng né về bên thoáng hơn
                self.avoid_dir = 1.0 if d_left >= d_right else -1.0
                side_text = 'TRÁI (bám bên phải)' if self.avoid_dir > 0 else 'PHẢI (bám bên trái)'
                # Cập nhật lại d_side / d_corner theo hướng vừa khóa
                d_side = self._sector_min(-self.avoid_dir * math.radians(70), math.radians(35))
                d_corner = self._sector_min(-self.avoid_dir * math.radians(45), math.radians(20))
                self.get_logger().info(
                    f'Phát hiện vật cản! d_front={d_front:.2f} m, '
                    f'd_left={d_left:.2f} m, d_right={d_right:.2f} m -> khóa né sang {side_text}'
                )
                self._set_state('AVOID_OBSTACLE')
                v, omega = self._compute_avoid_cmd(d_front, d_side, d_corner)
            else:
                if abs(alpha) > 0.35:
                    # Lệch hướng khá lớn -> xoay tại chỗ trước
                    v = 0.0
                    omega = clamp(self.k_alpha * alpha, -self.max_w, self.max_w)
                else:
                    v = clamp(self.k_rho * rho * max(0.0, math.cos(alpha)), 0.0, self.max_v)
                    omega = clamp(self.k_alpha * alpha, -self.max_w, self.max_w)

        elif self.state == 'AVOID_OBSTACLE':
            if rho <= self.dist_tol:
                if self.align_final_yaw:
                    self._set_state('ALIGN_FINAL_YAW')
                else:
                    self._finish_goal(rho, beta)
                return

            # Điều kiện rời biên (Leave Condition của Bug-0):
            # Phía trước thoáng VÀ hướng thẳng về đích thoáng VÀ đích không ở sau lưng
            if (
                d_front >= self.clear_dist
                and d_goal_dir >= min(rho, self.goal_clear_dist)
                and abs(alpha) < math.radians(100)
            ):
                self.get_logger().info(
                    f'Hướng về đích đã thoáng (d_front={d_front:.2f} m, '
                    f'd_goal={d_goal_dir:.2f} m, α={math.degrees(alpha):+.1f}°) -> rời biên!'
                )
                self._set_state('GO_TO_GOAL')
                return

            v, omega = self._compute_avoid_cmd(d_front, d_side, d_corner)

        elif self.state == 'ALIGN_FINAL_YAW':
            if abs(beta) <= self.yaw_tol:
                self._finish_goal(rho, beta)
                return
            omega = clamp(self.k_theta * beta, -self.max_w, self.max_w)

        self._publish_cmd(v, omega)

        # In log tiến độ mỗi 1 giây (20 chu kỳ ở 20 Hz)
        self.tick_count += 1
        if self.tick_count % 20 == 0:
            self.get_logger().info(
                f'[{self.state}] ρ={rho:.3f} m  α={math.degrees(alpha):+6.1f}° | '
                f'd_front={d_front:.2f}  d_side={d_side:.2f}  d_goal={d_goal_dir:.2f} m | '
                f'v={v:+.3f} m/s  ω={omega:+.3f} rad/s'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
