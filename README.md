# MobileRobotROS2

Workspace mô phỏng robot di động vi sai 2 bánh (kiểu TurtleBot3 Waffle Pi) trên **ROS 2 Jazzy**, **Gazebo Harmonic** và **RViz2**.

## Cấu trúc gói `src/mobilerobot`

```text
src/mobilerobot/
├── config/
│   └── gz_bridge.yaml          # Cầu nối topic Gazebo <-> ROS 2
├── launch/
│   ├── gazebo.launch.py        # Khởi chạy Gazebo, spawn robot, bridge, wheel_odometry & RViz2
│   └── rviz.launch.py          # Khởi chạy riêng RViz2
├── meshes/                     # File STL mô hình thân xe, bánh xe và LiDAR
├── mobilerobot/                # Các node Python (rclpy)
│   ├── wheel_teleop.py         # Điều khiển thủ công 2 bánh (φ̇L, φ̇R) theo động học thuận
│   ├── wheel_odometry.py       # Tính odometry & quỹ đạo từ /joint_states bằng 6 công thức động học thuận
│   ├── go_to_goal.py           # Điều khiển đi tới 1 điểm đích từ /goal_pose
│   ├── obstacle_avoidance.py   # Đi tới đích kèm né vật cản bằng LiDAR (Bug-0)
│   └── wander_avoidance.py     # Chạy tự do vô hạn và né vật cản bằng 2D LiDAR (Follow-the-Gap)
├── rviz/
│   └── mobilerobot.rviz        # Cấu hình hiển thị RViz2 (TF, RobotModel, Path, LaserScan, Goal)
├── urdf/
│   └── mobilerobot.urdf        # Mô hình URDF robot + cảm biến LiDAR, IMU, camera
└── worlds/
    └── sim_world.sdf           # Môi trường lục giác kèm 9 trụ tròn (kiểu TurtleBot3 World)
```

## Các node điều khiển

| Node | Chức năng |
| --- | --- |
| `wheel_teleop` | Điều khiển thủ công 2 bánh `(φ̇L, φ̇R)` và chuyển sang `/cmd_vel` theo động học thuận. |
| `wheel_odometry` | Đọc `/joint_states`, áp dụng 6 công thức động học thuận và xuất `/my_odom`, `/my_path`, `/gz_path`. |
| `go_to_goal` | Nhận điểm đích từ `/goal_pose` (2D Goal Pose trong RViz2) và điều khiển robot đi tới đích. |
| `obstacle_avoidance` | Kết hợp đi tới đích với né vật cản bằng `/scan` theo thuật toán **Bug-0**. |
| `wander_avoidance` | Tự chạy vô hạn không cần đích, né vật cản bằng `/scan` theo thuật toán **Follow-the-Gap (FTG)**. |

## Hướng dẫn build & chạy

```bash
# Build package
colcon build --packages-select mobilerobot
source install/setup.bash

# Mở Gazebo + RViz2 + wheel_odometry
ros2 launch mobilerobot gazebo.launch.py

# Mở thêm 1 terminal (đã source install/setup.bash) và chạy 1 node bất kỳ:
ros2 run mobilerobot wheel_teleop --ros-args -p use_sim_time:=true
ros2 run mobilerobot go_to_goal --ros-args -p use_sim_time:=true
ros2 run mobilerobot obstacle_avoidance --ros-args -p use_sim_time:=true
ros2 run mobilerobot wander_avoidance --ros-args -p use_sim_time:=true
```
