#!/usr/bin/env python3
"""
Node điều khiển robot vi sai đi tới 1 điểm đích (Go-to-Goal).

Luồng dữ liệu (vòng kín / closed-loop):
  /goal_pose (PoseStamped từ nút "2D Goal Pose" trên RViz)
        │
        ▼
  go_to_goal ──► tính sai số (ρ, α, β) so với /odom (hoặc /my_odom)
        │        └─► máy trạng thái 3 bước:
        │              ROTATE_TO_GOAL -> MOVE_TO_GOAL -> ALIGN_FINAL_YAW -> IDLE
        ▼
  /cmd_vel (v, ω) ──► Gazebo DiffDrive ──► robot di chuyển ──► cập nhật /odom

Gợi ý thí nghiệm tham số:
  ros2 run mobilerobot go_to_goal --ros-args -p use_sim_time:=true \
      -p odom_topic:=/my_odom -p k_rho:=0.6 -p k_alpha:=1.5 -p align_final_yaw:=true
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def normalize_angle(angle: float) -> float:
    """Đưa góc (rad) về khoảng [-π, π] để robot luôn quay theo phía gần nhất."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Chuyển quaternion đầy đủ sang góc yaw (quay quanh trục Z)."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class GoToGoalNode(Node):
    def __init__(self) -> None:
        super().__init__('go_to_goal')

        # ---------------- Khai báo tham số điều khiển ----------------
        # Topic odometry: mặc định /odom (Gazebo), có thể đổi sang /my_odom
        self.declare_parameter('odom_topic', '/odom')

        # Hệ số điều khiển tỷ lệ (P controller)
        self.declare_parameter('k_rho', 0.6)      # kéo robot tiến về phía đích theo khoảng cách ρ
        self.declare_parameter('k_alpha', 1.5)    # xoay mũi robot hướng về đích theo góc lệch α
        self.declare_parameter('k_theta', 1.5)    # xoay về đúng hướng đích cuối theo góc lệch β

        # Giới hạn vận tốc an toàn (phù hợp TurtleBot3 Waffle Pi)
        self.declare_parameter('max_linear_speed', 0.20)   # m/s
        self.declare_parameter('max_angular_speed', 1.0)   # rad/s

        # Ngưỡng dung sai và hysteresis tránh rung chuyển trạng thái
        self.declare_parameter('dist_tolerance', 0.05)       # m: coi như đã tới vị trí (x_g, y_g)
        self.declare_parameter('yaw_tolerance', 0.05)        # rad (~2.9°): coi như đã đúng hướng θ_g
        self.declare_parameter('heading_align_tol', 0.10)    # rad (~5.7°): thoát ROTATE -> MOVE
        self.declare_parameter('heading_realign_tol', 0.60)  # rad (~34°): lệch nhiều thì quay lại tại chỗ
        self.declare_parameter('align_final_yaw', True)      # có xoay về hướng mũi tên đích hay không

        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.k_rho = float(self.get_parameter('k_rho').value)
        self.k_alpha = float(self.get_parameter('k_alpha').value)
        self.k_theta = float(self.get_parameter('k_theta').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.dist_tol = float(self.get_parameter('dist_tolerance').value)
        self.yaw_tol = float(self.get_parameter('yaw_tolerance').value)
        self.heading_align_tol = float(self.get_parameter('heading_align_tol').value)
        self.heading_realign_tol = float(self.get_parameter('heading_realign_tol').value)
        self.align_final_yaw = bool(self.get_parameter('align_final_yaw').value)

        # ---------------- Trạng thái hiện tại của robot & đích ----------------
        self.has_odom = False
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_theta = 0.0

        # Trạng thái máy trạng thái: IDLE | ROTATE_TO_GOAL | MOVE_TO_GOAL | ALIGN_FINAL_YAW
        self.state = 'IDLE'
        self.tick_count = 0

        # ---------------- Giao tiếp ROS 2 ----------------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        # Vòng lặp điều khiển chạy ở 20 Hz (chu kỳ 0.05 s)
        self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f'go_to_goal sẵn sàng (odom={self.odom_topic}, '
            f'k_rho={self.k_rho}, k_alpha={self.k_alpha}, k_theta={self.k_theta}, '
            f'align_final_yaw={self.align_final_yaw}). '
            'Hãy dùng công cụ "2D Goal Pose" trên RViz2 để chọn điểm đích.'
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

        if not self.has_odom:
            self.get_logger().warn('Chưa nhận được odometry, tạm chờ trước khi chạy.')
            self._set_state('ROTATE_TO_GOAL')
            return

        rho = math.hypot(self.goal_x - self.x, self.goal_y - self.y)
        if rho > self.dist_tol:
            self._set_state('ROTATE_TO_GOAL')
        elif self.align_final_yaw:
            self._set_state('ALIGN_FINAL_YAW')
        else:
            beta = normalize_angle(self.goal_theta - self.theta)
            self._finish_goal(rho, beta)

    def control_loop(self) -> None:
        # Khi rảnh (IDLE) không publish /cmd_vel để không đè lên wheel_teleop
        if self.state == 'IDLE' or not self.has_odom:
            return

        # -------------------- TÍNH SAI SỐ (TỌA ĐỘ CỰC) --------------------
        # 1. Độ lệch vị trí trong hệ tọa độ odom
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y

        # 2. Khoảng cách đường thẳng từ robot tới đích: ρ = √(dx² + dy²)
        rho = math.hypot(dx, dy)

        # 3. Góc lệch giữa hướng mũi robot và đường nối tới đích:
        #    α = atan2(dy, dx) - θ  (chuẩn hóa về [-π, π])
        alpha = normalize_angle(math.atan2(dy, dx) - self.theta)

        # 4. Góc lệch giữa hướng cuối mong muốn và hướng hiện tại của robot:
        #    β = θ_g - θ  (chuẩn hóa về [-π, π])
        beta = normalize_angle(self.goal_theta - self.theta)
        # ------------------------------------------------------------------

        v = 0.0
        omega = 0.0

        if self.state == 'ROTATE_TO_GOAL':
            # Bước 1: Quay tại chỗ hướng mũi robot về phía đích (ICR trùng tâm robot)
            if rho <= self.dist_tol:
                if self.align_final_yaw:
                    self._set_state('ALIGN_FINAL_YAW')
                else:
                    self._finish_goal(rho, beta)
                return
            if abs(alpha) <= self.heading_align_tol:
                self._set_state('MOVE_TO_GOAL')
            omega = clamp(self.k_alpha * alpha, -self.max_w, self.max_w)

        elif self.state == 'MOVE_TO_GOAL':
            # Bước 2: Vừa tiến vừa bẻ lái để giữ mũi hướng về đích
            if rho <= self.dist_tol:
                if self.align_final_yaw:
                    self._set_state('ALIGN_FINAL_YAW')
                else:
                    self._finish_goal(rho, beta)
                return
            # Hysteresis: chỉ quay lại ROTATE_TO_GOAL nếu lệch lớn hơn ngưỡng trên
            if abs(alpha) > self.heading_realign_tol:
                self._set_state('ROTATE_TO_GOAL')
            # Nhân thêm max(0, cos(α)) để robot đi chậm lại khi mũi còn lệch hướng
            v = clamp(self.k_rho * rho * max(0.0, math.cos(alpha)), 0.0, self.max_v)
            omega = clamp(self.k_alpha * alpha, -self.max_w, self.max_w)

        elif self.state == 'ALIGN_FINAL_YAW':
            # Bước 3: Tới vị trí rồi thì quay tại chỗ cho khớp hướng mũi tên θ_g
            if abs(beta) <= self.yaw_tol:
                self._finish_goal(rho, beta)
                return
            omega = clamp(self.k_theta * beta, -self.max_w, self.max_w)

        self._publish_cmd(v, omega)

        # In log tiến độ mỗi 1 giây (20 chu kỳ ở 20 Hz)
        self.tick_count += 1
        if self.tick_count % 20 == 0:
            self.get_logger().info(
                f'[{self.state}] ρ={rho:.3f} m  α={math.degrees(alpha):+6.1f}°  '
                f'β={math.degrees(beta):+6.1f}° | v={v:+.3f} m/s  ω={omega:+.3f} rad/s'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GoToGoalNode()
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
