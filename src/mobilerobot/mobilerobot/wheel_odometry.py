#!/usr/bin/env python3
"""
Node tính Odometry và vẽ quỹ đạo bằng đúng 6 công thức động học thuận.

Luồng dữ liệu:
  /joint_states (góc bánh φL, φR)
        └─► CT1..CT6 ─► /my_odom (tư thế & vận tốc tự tính)
                     └─► /my_path (quỹ đạo màu xanh lá trong RViz)

  /odom (Gazebo chuẩn) ─► /gz_path (quỹ đạo màu đỏ để so sánh)

QUAN TRỌNG:
  Node này KHÔNG publish TF (odom -> base_footprint) vì plugin DiffDrive
  của Gazebo đã publish rồi. Trong cây TF, một frame con chỉ được có duy nhất
  một frame cha — nếu publish thêm sẽ làm TF bị giật/nhảy loạn.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import JointState


def normalize_angle(angle: float) -> float:
    """Đưa góc (rad) về khoảng [-π, π]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(z: float, w: float) -> float:
    """Trích góc yaw (quay quanh trục Z) từ quaternion phẳng (x=y=0)."""
    return 2.0 * math.atan2(z, w)


class WheelOdometryNode(Node):
    def __init__(self) -> None:
        super().__init__('wheel_odometry')

        # Khai báo thông số hình học của robot (khớp với mobilerobot.urdf)
        self.declare_parameter('wheel_radius', 0.033)          # r (m)
        self.declare_parameter('wheel_separation', 0.287)      # s (m)
        self.declare_parameter('left_joint', 'wheel_left_joint')
        self.declare_parameter('right_joint', 'wheel_right_joint')

        self.r = float(self.get_parameter('wheel_radius').value)
        self.s = float(self.get_parameter('wheel_separation').value)
        self.left_joint = str(self.get_parameter('left_joint').value)
        self.right_joint = str(self.get_parameter('right_joint').value)

        # Tư thế ước lượng (hệ tọa độ odom)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v_B = 0.0
        self.omega = 0.0

        # Giá trị lần trước để tính Δφ và Δt
        self.initialized = False
        self.phi_L_prev = 0.0
        self.phi_R_prev = 0.0
        self.time_prev = 0.0

        # Ngưỡng lưu điểm vào quỹ đạo (tránh message quá lớn)
        self.min_dist = 0.01       # m
        self.min_yaw = 0.05        # rad
        self.max_poses = 5000

        # Dữ liệu quỹ đạo tự tính (/my_path) và Gazebo (/gz_path)
        self.my_path = Path()
        self.my_path.header.frame_id = 'odom'
        self.last_my_pose: tuple[float, float, float] | None = None

        self.gz_path = Path()
        self.gz_path.header.frame_id = 'odom'
        self.last_gz_pose: tuple[float, float, float] | None = None

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/my_odom', 10)
        self.my_path_pub = self.create_publisher(Path, '/my_path', 10)
        self.gz_path_pub = self.create_publisher(Path, '/gz_path', 10)

        # Subscribers
        self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )
        self.create_subscription(
            Odometry, '/odom', self.gz_odom_callback, 10
        )

        # In trạng thái định kỳ mỗi 1 giây
        self.create_timer(1.0, self.log_status)

        self.get_logger().info(
            f'wheel_odometry sẵn sàng (r={self.r:.3f} m, s={self.s:.3f} m). '
            'Không publish TF để tránh xung đột với Gazebo.'
        )

    def _stamp_to_sec(self, stamp) -> float:
        """Đổi header.stamp sang giây; nếu bằng 0 thì lấy thời gian hiện tại của clock."""
        t = stamp.sec + stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        return t

    def _append_path(
        self,
        path_msg: Path,
        last_pose: tuple[float, float, float] | None,
        x: float,
        y: float,
        yaw: float,
        stamp,
    ) -> tuple[bool, tuple[float, float, float]]:
        """Chỉ thêm điểm mới khi robot đã đi > 1 cm hoặc quay > 0.05 rad."""
        if last_pose is not None:
            lx, ly, lyaw = last_pose
            dist = math.hypot(x - lx, y - ly)
            dyaw = abs(normalize_angle(yaw - lyaw))
            if dist <= self.min_dist and dyaw <= self.min_yaw:
                return False, last_pose

        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = 'odom'
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)

        path_msg.poses.append(ps)
        if len(path_msg.poses) > self.max_poses:
            path_msg.poses.pop(0)
        path_msg.header.stamp = stamp
        return True, (x, y, yaw)

    def joint_state_callback(self, msg: JointState) -> None:
        # Tìm vị trí chỉ số theo tên khớp (không giả định thứ tự cố định)
        try:
            idx_L = msg.name.index(self.left_joint)
            idx_R = msg.name.index(self.right_joint)
        except ValueError:
            return

        if len(msg.position) <= max(idx_L, idx_R):
            return

        # Dùng position (góc quay tích lũy φ, tương tự số tick encoder)
        # vì trên robot thật góc ổn định và ít nhiễu hơn velocity
        phi_L = msg.position[idx_L]
        phi_R = msg.position[idx_R]
        t = self._stamp_to_sec(msg.header.stamp)

        # Lần nhận đầu tiên: chỉ lưu mốc ban đầu
        if not self.initialized:
            self.phi_L_prev = phi_L
            self.phi_R_prev = phi_R
            self.time_prev = t
            self.initialized = True
            return

        dt = t - self.time_prev
        if dt <= 0.0:
            return

        # Tốc độ góc của từng bánh xe (đạo hàm rời rạc từ góc tích lũy)
        dphi_L = phi_L - self.phi_L_prev
        dphi_R = phi_R - self.phi_R_prev
        phi_dot_L = dphi_L / dt
        phi_dot_R = dphi_R / dt

        # Cập nhật giá trị lần trước
        self.phi_L_prev = phi_L
        self.phi_R_prev = phi_R
        self.time_prev = t

        # -------------------- 6 CÔNG THỨC ĐỘNG HỌC THUẬN --------------------
        # CT1: Vận tốc dài của bánh trái và bánh phải
        #      vL = r · φ̇L,  vR = r · φ̇R
        v_L = self.r * phi_dot_L
        v_R = self.r * phi_dot_R

        # CT2: Vận tốc dài của thân robot (tại tâm trục 2 bánh)
        #      vB = (vL + vR) / 2
        v_B = (v_L + v_R) / 2.0

        # CT3: Vận tốc góc của thân robot
        #      ω = (vR - vL) / s
        omega = (v_R - v_L) / self.s

        # CT4, CT5, CT6: Tốc độ biến thiên tư thế trong hệ odom:
        #      CT4: ẋ = vB · cos(θ)
        #      CT5: ẏ = vB · sin(θ)
        #      CT6: θ̇ = ω
        # Dùng góc giữa (midpoint: θ + ω·Δt/2) khi tích phân rời rạc để
        # chính xác hơn so với Euler thường khi robot đi theo cung tròn.
        theta_mid = self.theta + omega * dt / 2.0
        self.x += v_B * math.cos(theta_mid) * dt      # tích phân CT4
        self.y += v_B * math.sin(theta_mid) * dt      # tích phân CT5
        self.theta = normalize_angle(self.theta + omega * dt)  # tích phân CT6
        # --------------------------------------------------------------------

        self.v_B = v_B
        self.omega = omega

        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        # Publish /my_odom
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_footprint'
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom_msg.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom_msg.twist.twist.linear.x = self.v_B
        odom_msg.twist.twist.angular.z = self.omega
        self.odom_pub.publish(odom_msg)

        # Cập nhật và publish /my_path
        added, self.last_my_pose = self._append_path(
            self.my_path, self.last_my_pose, self.x, self.y, self.theta, stamp
        )
        if added:
            self.my_path_pub.publish(self.my_path)

    def gz_odom_callback(self, msg: Odometry) -> None:
        """Ghi lại quỹ đạo /odom của Gazebo lên /gz_path để so sánh trực quan."""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.z, q.w)

        added, self.last_gz_pose = self._append_path(
            self.gz_path, self.last_gz_pose, x, y, yaw, msg.header.stamp
        )
        if added:
            self.gz_path_pub.publish(self.gz_path)

    def log_status(self) -> None:
        if not self.initialized:
            return
        self.get_logger().info(
            f'x={self.x:+.3f} m  y={self.y:+.3f} m  '
            f'θ={math.degrees(self.theta):+6.1f}°  '
            f'vB={self.v_B:+.3f} m/s  ω={self.omega:+.3f} rad/s'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
