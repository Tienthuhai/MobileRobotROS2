#!/usr/bin/env python3
"""
Node điều khiển vận tốc góc 2 bánh xe (φ̇L, φ̇R) bằng bàn phím.

Lưu ý quan trọng:
  Plugin DiffDrive của Gazebo chỉ nhận đầu vào (v, ω) qua topic /cmd_vel,
  nên node này dùng CT1–CT3 (động học thuận) để quy đổi tốc độ 2 bánh do
  người dùng bấm phím sang (v, ω) trước khi publish lên /cmd_vel.
  Bên trong Gazebo, plugin sẽ tự giải động học ngược ngược lại ra φ̇L, φ̇R.
  (Trên robot thật, bạn sẽ gửi thẳng φ̇L, φ̇R xuống 2 động cơ.)

Chạy node này ở terminal riêng (cần stdin từ bàn phím):
  ros2 run mobilerobot wheel_teleop
"""

import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP_TEXT = """
============================================================
  ĐIỀU KHIỂN 2 BÁNH XE BẰNG BÀN PHÍM (wheel_teleop)
------------------------------------------------------------
  q / a : Tăng / giảm tốc độ bánh TRÁI  (φ̇L)
  e / d : Tăng / giảm tốc độ bánh PHẢI  (φ̇R)
  w / x : Tăng / giảm CẢ 2 bánh
  s / Space : Dừng cả 2 bánh (φ̇L = φ̇R = 0)
  Ctrl+C    : Dừng robot và thoát
============================================================
"""


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class WheelTeleopNode(Node):
    def __init__(self) -> None:
        super().__init__('wheel_teleop')

        # Khai báo các tham số ROS (có thể chỉnh bằng --ros-args -p ...)
        self.declare_parameter('wheel_radius', 0.033)      # r (m)
        self.declare_parameter('wheel_separation', 0.287)  # s (m)
        self.declare_parameter('step', 1.0)                # bước tăng/giảm (rad/s)
        self.declare_parameter('max_wheel_speed', 7.5)     # giới hạn ≈ 0.25 m/s

        self.r = float(self.get_parameter('wheel_radius').value)
        self.s = float(self.get_parameter('wheel_separation').value)
        self.step = float(self.get_parameter('step').value)
        self.max_speed = float(self.get_parameter('max_wheel_speed').value)

        # Trạng thái tốc độ góc mục tiêu của 2 bánh xe (rad/s)
        self.phi_dot_L = 0.0
        self.phi_dot_R = 0.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def handle_key(self, key: str) -> None:
        """Cập nhật φ̇L, φ̇R theo phím vừa nhấn."""
        k = key.lower()
        if k == 'q':
            self.phi_dot_L += self.step
        elif k == 'a':
            self.phi_dot_L -= self.step
        elif k == 'e':
            self.phi_dot_R += self.step
        elif k == 'd':
            self.phi_dot_R -= self.step
        elif k == 'w':
            self.phi_dot_L += self.step
            self.phi_dot_R += self.step
        elif k == 'x':
            self.phi_dot_L -= self.step
            self.phi_dot_R -= self.step
        elif k in ('s', ' '):
            self.phi_dot_L = 0.0
            self.phi_dot_R = 0.0
        else:
            return

        # Giới hạn tốc độ mỗi bánh trong [-max_speed, +max_speed]
        self.phi_dot_L = clamp(self.phi_dot_L, -self.max_speed, self.max_speed)
        self.phi_dot_R = clamp(self.phi_dot_R, -self.max_speed, self.max_speed)

    def publish_twist(self) -> tuple[float, float, float, float]:
        """Quy đổi (φ̇L, φ̇R) sang (v, ω) bằng CT1–CT3 và publish /cmd_vel."""
        # CT1: Vận tốc dài của từng bánh xe
        #      vL = r · φ̇L,  vR = r · φ̇R
        v_L = self.r * self.phi_dot_L
        v_R = self.r * self.phi_dot_R

        # CT2: Vận tốc dài của thân robot tại tâm trục 2 bánh
        #      vB = (vL + vR) / 2
        v_B = (v_L + v_R) / 2.0

        # CT3: Vận tốc góc của thân robot quanh trục Z đứng
        #      ω = (vR - vL) / s
        omega = (v_R - v_L) / self.s

        msg = Twist()
        msg.linear.x = v_B
        msg.angular.z = omega
        self.cmd_pub.publish(msg)

        return v_L, v_R, v_B, omega

    def stop(self) -> None:
        """Gửi lệnh dừng (0, 0) trước khi thoát."""
        self.phi_dot_L = 0.0
        self.phi_dot_R = 0.0
        self.cmd_pub.publish(Twist())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheelTeleopNode()

    print(HELP_TEXT)
    print(f'Tham số: r = {node.r:.3f} m, s = {node.s:.3f} m, '
          f'step = {node.step:.2f} rad/s, max = ±{node.max_speed:.2f} rad/s\n')

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        # Chế độ cbreak: đọc phím không cần nhấn Enter, vẫn giữ Ctrl+C và \n bình thường
        tty.setcbreak(fd)
        while rclpy.ok():
            # Đợi tối đa 0.1 s (~10 Hz) để đọc phím
            ready, _, _ = select.select([fd], [], [], 0.1)
            if ready:
                # Đọc hết các phím đang chờ trong bộ đệm bằng os.read để tránh buffering
                while select.select([fd], [], [], 0.0)[0]:
                    raw = os.read(fd, 1)
                    if not raw:
                        break
                    ch = raw.decode('utf-8', errors='ignore')
                    if ch == '\x03':  # phòng trường hợp Ctrl+C đến dạng ký tự
                        raise KeyboardInterrupt
                    node.handle_key(ch)

            v_L, v_R, v_B, omega = node.publish_twist()
            sys.stdout.write(
                f'\rφ̇L={node.phi_dot_L:+5.2f} rad/s  φ̇R={node.phi_dot_R:+5.2f} rad/s | '
                f'vL={v_L:+5.3f} m/s  vR={v_R:+5.3f} m/s | '
                f'vB={v_B:+5.3f} m/s  ω={omega:+5.3f} rad/s   '
            )
            sys.stdout.flush()

            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        # Khôi phục trạng thái terminal và dừng robot an toàn
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.stop()
        print('\nĐã gửi lệnh dừng và thoát wheel_teleop.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
