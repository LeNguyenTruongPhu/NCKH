from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('mpc_drone')
    quad_model_path = os.path.join(pkg_share, 'models', 'quadrotor', 'model.sdf')
    gate_model_path = os.path.join(pkg_share, 'models', 'gate', 'model.sdf')

    return LaunchDescription(
        [
            ExecuteProcess(
                cmd=['gz', 'sim', '--force-version', '8', '-r', 'empty.sdf'],
                output='screen',
            ),
            TimerAction(
                period=3.0,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            'gz',
                            'service',
                            '--force-version',
                            '8',
                            '-s',
                            '/world/empty/create',
                            '--reqtype',
                            'gz.msgs.EntityFactory',
                            '--reptype',
                            'gz.msgs.Boolean',
                            '--timeout',
                            '5000',
                            '--req',
                            f'sdf_filename: "{quad_model_path}"',
                        ],
                        output='screen',
                    ),
                    ExecuteProcess(
                        cmd=[
                            'gz',
                            'service',
                            '--force-version',
                            '8',
                            '-s',
                            '/world/empty/create',
                            '--reqtype',
                            'gz.msgs.EntityFactory',
                            '--reptype',
                            'gz.msgs.Boolean',
                            '--timeout',
                            '5000',
                            '--req',
                            f'sdf_filename: "{gate_model_path}"',
                        ],
                        output='screen',
                    ),
                ],
            ),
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
                output='screen',
            ),
            Node(
                package='mpc_drone',
                executable='gate_publisher',
                output='screen',
            ),
            Node(
                package='mpc_drone',
                executable='gate_mover',
                parameters=[{'world_name': 'empty', 'entity_name': 'gate'}],
                output='screen',
            ),
            Node(
                package='mpc_drone',
                executable='mpc_node_gate',
                output='screen',
            ),
        ]
    )

