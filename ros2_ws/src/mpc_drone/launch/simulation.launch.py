from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    model_path = os.path.join(
        get_package_share_directory('mpc_drone'),
        'models',
        'quadrotor',
        'model.sdf',
    )

    return LaunchDescription([

        # 1. Khởi động Gazebo
        ExecuteProcess(
            cmd=['gz', 'sim', '--force-version', '8', '-r', 'empty.sdf'],
            output='screen'
        ),

        # 2. Spawn drone sau 3 giây (chờ Gazebo khởi động)
        TimerAction(period=3.0, actions=[
            ExecuteProcess(
                cmd=[
                    'gz', 'service', '--force-version', '8', '-s', '/world/empty/create',
                    '--reqtype', 'gz.msgs.EntityFactory',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '5000',
                    '--req', f'sdf_filename: "{model_path}"'
                ],
                output='screen'
            ),
        ]),

        # 3. ROS-GZ Bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/model/quadrotor/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            ],
            remappings=[
                ('/model/quadrotor/odometry', '/odom'),
            ],
            output='screen'
        ),

        # 4. MPC Node
        Node(
            package='mpc_drone',
            executable='mpc_node',
            output='screen'
        ),
    ])
