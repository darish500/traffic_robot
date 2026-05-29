"""
traffic_simulation.launch.py
No Nav2. Robot drives via direct cmd_vel from robot_behavior node.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, TimerAction,
    SetEnvironmentVariable, LogInfo,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    LaunchConfiguration, Command, FindExecutable, PythonExpression,
)
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('traffic_robot')

    world_file = os.path.join(pkg, 'worlds', 'traffic_city.sdf')
    urdf_file  = os.path.join(pkg, 'urdf',   'delivery_robot.urdf.xacro')
    rviz_cfg   = os.path.join(pkg, 'config', 'traffic_robot.rviz')

    use_sim_time_arg  = DeclareLaunchArgument('use_sim_time',    default_value='true')
    headless_arg      = DeclareLaunchArgument('headless',        default_value='false')
    green_dur_arg     = DeclareLaunchArgument('green_duration',  default_value='12.0')
    yellow_dur_arg    = DeclareLaunchArgument('yellow_duration', default_value='3.0')
    red_dur_arg       = DeclareLaunchArgument('red_duration',    default_value='10.0')

    use_sim_time = LaunchConfiguration('use_sim_time')
    headless     = LaunchConfiguration('headless')
    green_dur    = LaunchConfiguration('green_duration')
    yellow_dur   = LaunchConfiguration('yellow_duration')
    red_dur      = LaunchConfiguration('red_duration')

    is_headless = PythonExpression(["'", headless, "' == 'true'"])

    robot_desc = {
        'robot_description': Command([FindExecutable(name='xacro'), ' ', urdf_file])
    }

    gz_env = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(pkg, 'worlds') + ':' + os.path.join(pkg, 'urdf'),
    )

    # ── 1. Gazebo Sim ──────────────────────────────────────────────────────────
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '--render-engine', 'ogre2', '-r', world_file],
        output='screen',
        condition=UnlessCondition(is_headless),
    )
    gazebo_hl = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', world_file],
        output='screen',
        condition=IfCondition(is_headless),
    )

    # ── 2. Robot State Publisher ───────────────────────────────────────────────
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_desc, {'use_sim_time': use_sim_time}],
    )

    # ── 3. GZ <-> ROS2 bridge ─────────────────────────────────────────────────
    bridge = TimerAction(period=3.0, actions=[
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_ros2_bridge',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            ],
        )
    ])

    # ── 4. Spawn robot ─────────────────────────────────────────────────────────
    spawn = TimerAction(period=5.0, actions=[
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_delivery_robot',
            output='screen',
            arguments=[
                '-world', 'traffic_city',
                '-name',  'delivery_robot',
                '-topic', '/robot_description',
                '-x', '-50.0', '-y', '-2.5', '-z', '0.2',
                '-R', '0.0', '-P', '0.0', '-Y', '0.0',
            ],
        )
    ])

    # ── 5. Traffic Light Controller ────────────────────────────────────────────
    traffic_light = TimerAction(period=6.0, actions=[
        Node(
            package='traffic_robot',
            executable='traffic_light_controller',
            name='traffic_light_controller',
            output='screen',
            parameters=[{
                'use_sim_time':    use_sim_time,
                'green_duration':  green_dur,
                'yellow_duration': yellow_dur,
                'red_duration':    red_dur,
                'start_phase':     'GREEN',
            }],
        )
    ])

    # ── 6. Robot Behavior (direct cmd_vel, no Nav2) ────────────────────────────
    behavior = TimerAction(period=8.0, actions=[
        Node(
            package='traffic_robot',
            executable='robot_behavior',
            name='robot_behavior',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        )
    ])

    # ── 7. RViz2 ──────────────────────────────────────────────────────────────
    rviz = TimerAction(period=6.0, actions=[
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_cfg],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=UnlessCondition(is_headless),
        )
    ])

    return LaunchDescription([
        use_sim_time_arg, headless_arg,
        green_dur_arg, yellow_dur_arg, red_dur_arg,
        gz_env,
        LogInfo(msg='[1/7] Gazebo Sim'),
        gazebo, gazebo_hl,
        LogInfo(msg='[2/7] Robot State Publisher'),
        rsp,
        LogInfo(msg='[3/7] GZ bridge'),
        bridge,
        LogInfo(msg='[4/7] Spawn robot'),
        spawn,
        LogInfo(msg='[5/7] Traffic light controller'),
        traffic_light,
        LogInfo(msg='[6/7] Robot behavior (direct drive)'),
        behavior,
        LogInfo(msg='[7/7] RViz2'),
        rviz,
    ])
