import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mobilerobot')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    urdf_file = os.path.join(pkg_share, 'urdf', 'mobilerobot.urdf')
    world_file = os.path.join(pkg_share, 'worlds', 'sim_world.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'mobilerobot.rviz')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 alongside Gazebo',
    )

    # Safe open-lane spawn position (cylinder_2_2 occupies (0, 0))
    x_pose_arg = DeclareLaunchArgument(
        'x_pose',
        default_value='-1.70',
        description='Initial X position of the robot',
    )
    y_pose_arg = DeclareLaunchArgument(
        'y_pose',
        default_value='-0.55',
        description='Initial Y position of the robot',
    )

    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    # Let Gazebo resolve package://mobilerobot/meshes/...
    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(pkg_share),
    )

    # Start Gazebo Harmonic
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # Publish TF from URDF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    # Spawn robot into Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'mobilerobot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x_pose'),
            '-y', LaunchConfiguration('y_pose'),
            '-z', '0.05',
        ],
    )

    # Bridge Gazebo <-> ROS 2 topics
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config}],
    )

    # Compute odometry & paths from /joint_states using the 6 forward-kinematics formulas
    wheel_odometry = Node(
        package='mobilerobot',
        executable='wheel_odometry',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # Launch RViz2
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        use_rviz_arg,
        x_pose_arg,
        y_pose_arg,
        set_gz_resource_path,
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
        wheel_odometry,
        rviz2,
    ])
