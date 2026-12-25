#!/usr/bin/env python3
"""
Node tự chạy vô hạn và né vật cản bằng 2D LiDAR — Thuật toán Follow-the-Gap (FTG).

Khác với obstacle_avoidance (Bug-0 cần /goal_pose), node này KHÔNG cần đích
và KHÔNG cần /odom: chỉ đọc /scan rồi tự tìm khe hở rộng nhất để lướt qua
các trụ tròn và tường bao mãi mãi cho tới khi bạn bấm Ctrl+C.

5 bước của thuật toán Follow-the-Gap (FTG):
  1. Lấy bán cầu phía trước [-90°, +90°] từ /scan và sắp xếp góc tăng dần.
     (Quan trọng: /scan có angle_min = 0 -> 2π nên tia phía trước bị tách làm
      2 đoạn 0..90° và -90°..0°, bắt buộc phải sort lại theo góc [-π/2, +π/2]
      để không làm đứt đôi khe hở đi ngang qua góc 0°.)
  2. Thổi phồng vùng đệm an toàn (Safety Bubble): mỗi tia có vật cản gần hơn
     gap_threshold sẽ đánh dấu "bị chắn" cả vùng ±inflate_angle_deg xung quanh
     để bù cho bề rộng thân xe.
  3. Tìm đoạn tia TRỐNG liên tiếp rộng nhất (the widest free gap).
  4. Lái vào tâm khe hở đó (target_angle) và tự giảm tốc khi cua gắt hoặc gần vật cản.
  5. Khi phía trước quá sát hoặc không còn khe trống: chuyển sang TURN_ESCAPE,
     khóa hướng xoay (tránh lắc trái/phải) cho tới khi phía trước thoáng trở lại.

Chạy thử:
  ros2 run mobilerobot wander_avoidance --ros-args -p use_sim_time:=true
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


def normalize_angle(angle: float) -> float:
    """Đưa góc (rad) về khoảng [-π, π]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class WanderAvoidanceNode(Node):
    def __init__(self) -> None:
        super().__init__('wander_avoidance')

        # ---------------- Tham số ROS 2 ----------------
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('max_linear_speed', 0.20)       # m/s
        self.declare_parameter('max_angular_speed', 0.90)      # rad/s
        self.declare_parameter('stop_distance', 0.45)          # m: < ngưỡng này -> TURN_ESCAPE
        self.declare_parameter('clear_distance', 0.65)         # m: hysteresis thoáng để đi tiếp
        self.declare_parameter('emergency_distance', 0.32)     # m: quá sát góc rộng [-60°, +60°]
        self.declare_parameter('gap_threshold', 0.80)          # m: tia >= ngưỡng này là "trống"
        self.declare_parameter('bubble_radius', 0.23)          # m: bán kính vùng đệm động (nửa thân xe 0.153 m + ~8 cm dự phòng)
        self.declare_parameter('gap_continuity_weight', 0.6)   # phạt nhảy khe xa hướng lái cũ (chống lắc trái/phải)
        self.declare_parameter('k_steer', 1.4)                 # hệ số lái P về tâm khe hở
        self.declare_parameter('escape_turn_speed', 0.70)      # rad/s: tốc độ xoay thoát góc

        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.stop_dist = float(self.get_parameter('stop_distance').value)
        self.clear_dist = float(self.get_parameter('clear_distance').value)
        self.emergency_dist = float(self.get_parameter('emergency_distance').value)
        self.gap_threshold = float(self.get_parameter('gap_threshold').value)
        self.bubble_radius = float(self.get_parameter('bubble_radius').value)
        self.gap_cont_weight = float(self.get_parameter('gap_continuity_weight').value)
        self.k_steer = float(self.get_parameter('k_steer').value)
        self.escape_w = float(self.get_parameter('escape_turn_speed').value)

        # ---------------- Trạng thái ----------------
        self.has_scan = False
        self.scan_rays: list[tuple[float, float]] = []
        self.front_rays: list[tuple[float, float]] = []
        self.range_max = 3.5

        # Trạng thái: WANDER_FTG | TURN_ESCAPE
        self.state = 'WANDER_FTG'
        # Hướng xoay thoát được khóa khi vào TURN_ESCAPE: +1.0 (trái) hoặc -1.0 (phải)
        self.escape_dir = 1.0
        # Nhớ góc lái lần trước để ưu tiên giữ hướng liên tục, chống lắc đối xứng
        self.prev_target_angle = 0.0
        self.tick_count = 0

        # ---------------- Giao tiếp ROS 2 ----------------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, 10)
        self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info(
            f'wander_avoidance (Follow-the-Gap) sẵn sàng '
            f'(scan={self.scan_topic}, max_v={self.max_v:.2f} m/s, '
            f'gap={self.gap_threshold:.2f} m, bubble_r={self.bubble_radius:.2f} m). '
            'Robot sẽ tự chạy vô hạn và né vật cản — bấm Ctrl+C để dừng.'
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

    def scan_callback(self, msg: LaserScan) -> None:
        self.range_max = float(msg.range_max)
        rays: list[tuple[float, float]] = []
        front: list[tuple[float, float]] = []
        half_pi = math.pi / 2.0

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or r < msg.range_min:
                continue
            dist = self.range_max if (math.isinf(r) or r > self.range_max) else float(r)
            angle = normalize_angle(msg.angle_min + i * msg.angle_increment)
            rays.append((angle, dist))
            if -half_pi <= angle <= half_pi:
                front.append((angle, dist))

        # Sắp xếp tia phía trước theo góc tăng dần [-90° .. +90°]
        front.sort(key=lambda item: item[0])

        self.scan_rays = rays
        self.front_rays = front
        self.has_scan = True

    def _sector_min(self, center_rad: float, half_width_rad: float) -> float:
        min_d = self.range_max
        for angle, dist in self.scan_rays:
            if abs(normalize_angle(angle - center_rad)) <= half_width_rad:
                if dist < min_d:
                    min_d = dist
        return min_d

    def _find_best_gap(self, update_prev: bool = True) -> tuple[float, float] | None:
        """
        Tìm khe hở tốt nhất trên bán cầu phía trước sau khi thổi phồng safety bubble ĐỘNG:
          bubble_rad = arcsin(min(1, bubble_radius / dist_i))
        và chấm điểm có ưu tiên giữ hướng lái liên tục để chống lắc trái–phải.
        Trả về (target_angle_rad, gap_width_deg) hoặc None nếu bị chắn kín.
        """
        n = len(self.front_rays)
        if n == 0:
            return None

        # Bước 2: Đánh dấu vùng bị chắn kèm Safety Bubble động theo khoảng cách
        free = [True] * n
        for i, (angle_i, dist_i) in enumerate(self.front_rays):
            if dist_i < self.gap_threshold:
                bubble_rad = math.asin(min(1.0, self.bubble_radius / max(dist_i, 0.05)))
                for j, (angle_j, _) in enumerate(self.front_rays):
                    if abs(angle_j - angle_i) <= bubble_rad:
                        free[j] = False

        # Bước 3: Chấm điểm các khe hở liên tiếp (bỏ qua khe quá hẹp < 12°)
        # score = độ_rộng_khe - trọng_số * |tâm_khe - góc_lái_cũ|
        min_gap_width = math.radians(12.0)
        best_score = -float('inf')
        best_width = 0.0
        best_angle: float | None = None

        start: int | None = None
        for i in range(n + 1):
            is_free = (i < n) and free[i]
            if is_free and start is None:
                start = i
            elif not is_free and start is not None:
                end = i - 1
                width = self.front_rays[end][0] - self.front_rays[start][0]
                if width >= min_gap_width:
                    center = 0.5 * (self.front_rays[start][0] + self.front_rays[end][0])
                    score = width - self.gap_cont_weight * abs(center - self.prev_target_angle)
                    if score > best_score:
                        best_score = score
                        best_width = width
                        best_angle = center
                start = None

        if best_angle is None:
            return None

        # Bước 4: Lưu lại hướng lái khi ở WANDER_FTG để lần lặp sau không bị nhảy qua lại
        if update_prev:
            self.prev_target_angle = best_angle
        return best_angle, math.degrees(best_width)

    def _escape_cmd(self, d_front: float, d_back: float) -> tuple[float, float]:
        """Lệnh thoát góc hẹp: nếu quá sát phía trước và phía sau thoáng thì hơi lùi vừa xoay."""
        if d_front < 0.30 and d_back > 0.35:
            return -0.05, self.escape_dir * self.escape_w
        return 0.0, self.escape_dir * self.escape_w

    def control_loop(self) -> None:
        if not self.has_scan:
            return

        d_front = self._sector_min(0.0, math.radians(35))
        d_front_wide = self._sector_min(0.0, math.radians(60))
        d_left = self._sector_min(math.pi / 2.0, math.radians(45))
        d_right = self._sector_min(-math.pi / 2.0, math.radians(45))
        d_back = self._sector_min(math.pi, math.radians(35))

        v = 0.0
        omega = 0.0
        gap_width_deg = 0.0
        target_deg = 0.0

        if self.state == 'WANDER_FTG':
            if d_front < self.stop_dist or d_front_wide < self.emergency_dist:
                # Khóa hướng xoay về phía thoáng hơn rồi chuyển sang TURN_ESCAPE
                self.escape_dir = 1.0 if d_left >= d_right else -1.0
                side = 'TRÁI' if self.escape_dir > 0 else 'PHẢI'
                self.get_logger().info(
                    f'Vật cản sát (d_front={d_front:.2f} m, wide={d_front_wide:.2f} m, '
                    f'd_left={d_left:.2f} m, d_right={d_right:.2f} m) -> khóa xoay {side}'
                )
                self._set_state('TURN_ESCAPE')
                v, omega = self._escape_cmd(d_front, d_back)
            else:
                gap = self._find_best_gap()
                if gap is None:
                    self.escape_dir = 1.0 if d_left >= d_right else -1.0
                    side = 'TRÁI' if self.escape_dir > 0 else 'PHẢI'
                    self.get_logger().info(
                        f'Không còn khe trống sau khi thổi phồng bubble -> khóa xoay {side}'
                    )
                    self._set_state('TURN_ESCAPE')
                    v, omega = self._escape_cmd(d_front, d_back)
                else:
                    target_angle, gap_width_deg = gap
                    target_deg = math.degrees(target_angle)
                    omega = clamp(self.k_steer * target_angle, -self.max_w, self.max_w)
                    # Không bò tiến vào vật cản khi cần cua gắt (> 55°): xoay tại chỗ trước
                    if abs(target_angle) > math.radians(55.0):
                        v = 0.0
                    else:
                        turn_scale = max(0.0, math.cos(target_angle))
                        dist_scale = clamp((d_front - self.stop_dist) / 0.45, 0.25, 1.0)
                        v = self.max_v * turn_scale * dist_scale

        elif self.state == 'TURN_ESCAPE':
            gap = self._find_best_gap(update_prev=False)
            if (
                d_front >= self.clear_dist
                and d_front_wide >= self.emergency_dist + 0.08
                and gap is not None
                and abs(gap[0]) <= math.radians(35.0)
            ):
                # Đã xoay đủ để mũi hướng thẳng vào khe thoáng (±35°) -> tránh giật qua lại
                self.prev_target_angle = gap[0]
                self.get_logger().info(
                    f'Đã xoay hướng về khe thoáng (d_front={d_front:.2f} m, '
                    f'gap={gap[1]:.0f}°, steer={math.degrees(gap[0]):+.1f}°) -> tiếp tục Follow-the-Gap!'
                )
                self._set_state('WANDER_FTG')
            else:
                v, omega = self._escape_cmd(d_front, d_back)

        self._publish_cmd(v, omega)

        self.tick_count += 1
        if self.tick_count % 20 == 0:
            self.get_logger().info(
                f'[{self.state}] d_front={d_front:.2f} m  gap={gap_width_deg:4.0f}°  '
                f'steer={target_deg:+5.1f}° | v={v:+.3f} m/s  ω={omega:+.3f} rad/s'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WanderAvoidanceNode()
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
