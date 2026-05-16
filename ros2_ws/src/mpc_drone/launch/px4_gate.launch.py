import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # PX4 SITL + MicroXRCEAgent chạy ở terminal riêng. PHẢI dùng model có camera:
    #   cd ~/PX4-Autopilot
    #   make px4_sitl gz_x500_mono_cam
    # (model 'x500' mặc định KHÔNG có camera, gate_detector sẽ không nhận được ảnh)
    #
    # Flow:
    #   - spawn gate vào world
    #   - bridge ảnh camera Gazebo -> ROS topic /camera
    #   - gate_detector (HSV) phát hiện gate xanh -> publish /gate_pose
    #   - MPC bay qua gate dựa hoàn toàn trên /gate_pose từ camera (không dùng tọa độ)
    #   - rqt_image_view hiển thị màn hình camera

    world_arg = DeclareLaunchArgument('world_name', default_value='default')
    model_arg = DeclareLaunchArgument('px4_model', default_value='x500_mono_cam_0')
    show_view_arg = DeclareLaunchArgument('show_image_view', default_value='true')
    # Default YAML path = config/gates.yaml trong package share. Set rỗng để dùng random.
    default_yaml = os.path.join(
        get_package_share_directory('mpc_drone'), 'config', 'gates.yaml'
    )
    gates_yaml_arg = DeclareLaunchArgument(
        'gates_yaml', default_value=default_yaml,
        description='Path tới file YAML chứa gate positions. Để trống = random mode.'
    )
    num_gates_arg = DeclareLaunchArgument('num_gates', default_value='10')
    north_min_arg = DeclareLaunchArgument('north_min', default_value='8.0')
    north_max_arg = DeclareLaunchArgument('north_max', default_value='240.0')  # khớp gate cuối 216m + landing 5m + buffer
    east_max_arg = DeclareLaunchArgument('east_max', default_value='5.0')      # lệch trái/phải mạnh -> drone rẽ
    height_min_arg = DeclareLaunchArgument('height_min', default_value='1.8')
    height_max_arg = DeclareLaunchArgument('height_max', default_value='3.5')
    min_gap_arg = DeclareLaunchArgument('min_gap', default_value='14.0')       # gate cách >=14m -> camera detect dài hơi
    seed_arg = DeclareLaunchArgument('seed', default_value='42')

    world_name = LaunchConfiguration('world_name')
    px4_model = LaunchConfiguration('px4_model')
    show_image_view = LaunchConfiguration('show_image_view')
    def _i(name):
        return ParameterValue(LaunchConfiguration(name), value_type=int)

    def _f(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    gz_image_topic = PythonExpression([
        "'/world/' + '", world_name,
        "' + '/model/' + '", px4_model,
        "' + '/link/camera_link/sensor/camera/image'",
    ])

    return LaunchDescription([
        world_arg,
        model_arg,
        show_view_arg,
        gates_yaml_arg,
        num_gates_arg,
        north_min_arg,
        north_max_arg,
        east_max_arg,
        height_min_arg,
        height_max_arg,
        min_gap_arg,
        seed_arg,

        # Spawn gate sau khi Gazebo đã chạy
        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='mpc_drone',
                    executable='gate_spawner',
                    parameters=[{
                        'world_name': world_name,
                        'entity_prefix': 'gate',
                        'gates_yaml': LaunchConfiguration('gates_yaml'),
                        'num_gates': _i('num_gates'),
                        'north_min': _f('north_min'),
                        'north_max': _f('north_max'),
                        'east_max': _f('east_max'),
                        'height_min': _f('height_min'),
                        'height_max': _f('height_max'),
                        'min_gap': _f('min_gap'),
                        'seed': _i('seed'),
                    }],
                    output='screen',
                ),
                # Cây (oak/pine/bush) + đá + bụi cỏ + xen kẽ trong hành lang giữa các gate
                Node(
                    package='mpc_drone',
                    executable='scenery_spawner',
                    parameters=[{
                        'world_name': world_name,
                        'north_min': -5.0,
                        'north_max': 340.0,
                        'east_min': -50.0,
                        'east_max': 50.0,
                        'corridor_half': 6.5,
                        # Ngoài hành lang
                        'num_trees': 60,
                        'num_rocks': 50,
                        'num_grass': 0,         # bỏ cỏ nhỏ
                        # Xen kẽ giữa các gate (trong hành lang)
                        'num_corridor_rocks': 70,
                        'num_corridor_grass': 0, # bỏ cỏ nhỏ trong hành lang
                        'num_corridor_bushes': 25,
                        'gate_clear_radius': 3.5,
                        'seed': 7,
                        'use_fuel_trees': True,
                        # YAML manual cho gate (ưu tiên hơn các param random bên dưới)
                        'gates_yaml': LaunchConfiguration('gates_yaml'),
                        # Phải khớp gate_spawner để regen đúng vị trí gate (fallback)
                        'gate_seed': _i('seed'),
                        'gate_num': _i('num_gates'),
                        'gate_east_max': _f('east_max'),
                        'gate_height_min': _f('height_min'),
                        'gate_height_max': _f('height_max'),
                        'gate_min_gap': _f('min_gap'),
                    }],
                    output='screen',
                ),
            ],
        ),

        # Bridge ảnh từ Gazebo -> ROS dưới tên /camera
        Node(
            package='ros_gz_image',
            executable='image_bridge',
            arguments=[gz_image_topic],
            remappings=[(gz_image_topic, '/camera')],
            output='screen',
        ),

        # Dò gate xanh từ /camera -> publish /gate_pose
        Node(
            package='mpc_drone',
            executable='gate_detector',
            parameters=[{
                'image_topic': '/camera',
                'hfov_rad': 1.74,
                'img_width': 1280,
                'img_height': 960,
                'publish_static_fallback': False,
            }],
            output='screen',
        ),

        # MPC bay qua gate dùng /gate_pose từ camera
        Node(
            package='mpc_drone',
            executable='mpc_node_px4_gate',
            parameters=[{
                'timer_dt': 0.02,
                'offboard_after_s': 1.0,
                'arm_after_s': 2.0,
                'gates_yaml': LaunchConfiguration('gates_yaml'),
                'num_gates': _i('num_gates'),
                'north_min': _f('north_min'),
                'north_max': _f('north_max'),
                'east_max': _f('east_max'),
                'height_min': _f('height_min'),
                'height_max': _f('height_max'),
                'min_gap': _f('min_gap'),
                'seed': _i('seed'),
            }],
            output='screen',
        ),

        # Hiển thị màn hình camera
        ExecuteProcess(
            cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/camera'],
            output='screen',
            condition=IfCondition(show_image_view),
        ),
    ])
