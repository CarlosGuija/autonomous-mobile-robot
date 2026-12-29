"""Launch TurtleBot 4 Gazebo with the project-owned odometry calibration."""

from ament_index_python.packages import get_package_share_directory

from irobot_create_common_bringup.namespace import GetNamespacedName
from irobot_create_common_bringup.offset import (
    OffsetParser,
    RotationalOffsetX,
    RotationalOffsetY,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    """Create the official simulator graph with calibrated Create 3 control."""
    pkg_controller = get_package_share_directory('turtlebot4_controller')
    pkg_turtlebot4 = get_package_share_directory('turtlebot4_gz_bringup')
    pkg_description = get_package_share_directory('turtlebot4_description')
    pkg_viz = get_package_share_directory('turtlebot4_viz')
    pkg_create_common = get_package_share_directory(
        'irobot_create_common_bringup'
    )
    pkg_create_gz = get_package_share_directory('irobot_create_gz_bringup')

    namespace = LaunchConfiguration('namespace')
    model = LaunchConfiguration('model')
    use_sim_time = LaunchConfiguration('use_sim_time')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    robot_name = GetNamespacedName(namespace, 'turtlebot4')
    dock_name = GetNamespacedName(namespace, 'standard_dock')

    robot_description = PathJoinSubstitution([
        pkg_description,
        'launch',
        'robot_description.launch.py',
    ])
    dock_description = PathJoinSubstitution([
        pkg_create_common,
        'launch',
        'dock_description.launch.py',
    ])
    bridge = PathJoinSubstitution([
        pkg_turtlebot4,
        'launch',
        'ros_gz_bridge.launch.py',
    ])
    turtlebot_nodes = PathJoinSubstitution([
        pkg_turtlebot4,
        'launch',
        'turtlebot4_nodes.launch.py',
    ])
    create3_gz_nodes = PathJoinSubstitution([
        pkg_create_gz,
        'launch',
        'create3_gz_nodes.launch.py',
    ])
    calibrated_create3_nodes = PathJoinSubstitution([
        pkg_controller,
        'launch',
        'calibrated_create3_nodes.launch.py',
    ])
    localization = PathJoinSubstitution([
        get_package_share_directory('turtlebot4_navigation'),
        'launch',
        'localization.launch.py',
    ])
    slam = PathJoinSubstitution([
        get_package_share_directory('turtlebot4_navigation'),
        'launch',
        'slam.launch.py',
    ])
    nav2 = PathJoinSubstitution([
        get_package_share_directory('turtlebot4_navigation'),
        'launch',
        'nav2.launch.py',
    ])
    rviz = PathJoinSubstitution([
        pkg_viz,
        'launch',
        'view_navigation.launch.py',
    ])

    x_dock = OffsetParser(x, RotationalOffsetX(0.157, yaw))
    y_dock = OffsetParser(y, RotationalOffsetY(0.157, yaw))
    z_robot = OffsetParser(z, -0.0025)
    yaw_dock = OffsetParser(yaw, 3.1416)

    robot_group = GroupAction([
        PushRosNamespace(namespace),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([robot_description]),
            launch_arguments=[
                ('model', model),
                ('use_sim_time', use_sim_time),
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([dock_description]),
            launch_arguments={'gazebo': 'ignition'}.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', robot_name,
                '-x', x,
                '-y', y,
                '-z', z_robot,
                '-Y', yaw,
                '-topic', 'robot_description',
            ],
            output='screen',
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', dock_name,
                '-x', x_dock,
                '-y', y_dock,
                '-z', z,
                '-Y', yaw_dock,
                '-topic', 'standard_dock_description',
            ],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([bridge]),
            launch_arguments=[
                ('model', model),
                ('robot_name', robot_name),
                ('dock_name', dock_name),
                ('namespace', namespace),
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([turtlebot_nodes]),
            launch_arguments=[('model', model)],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([calibrated_create3_nodes]),
            launch_arguments=[
                ('namespace', namespace),
                ('control_params_file', LaunchConfiguration('control_params_file')),
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([create3_gz_nodes]),
            launch_arguments=[
                ('robot_name', robot_name),
                ('dock_name', dock_name),
            ],
        ),
        Node(
            name='rplidar_stf',
            package='tf2_ros',
            executable='static_transform_publisher',
            output='screen',
            arguments=[
                '0', '0', '0', '0', '0', '0.0',
                'rplidar_link', [robot_name, '/rplidar_link/rplidar'],
            ],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        Node(
            name='camera_stf',
            package='tf2_ros',
            executable='static_transform_publisher',
            output='screen',
            arguments=[
                '0', '0', '0', '1.5707', '-1.5707', '0',
                'oakd_rgb_camera_optical_frame',
                [robot_name, '/oakd_rgb_camera_frame/rgbd_camera'],
            ],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
    ])

    def optional_include(path, arguments, condition):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource([path]),
            launch_arguments=arguments,
            condition=IfCondition(condition),
        )

    arguments = [
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value='warehouse'),
        DeclareLaunchArgument('model', default_value='standard'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('nav2', default_value='false'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'control_params_file',
            default_value=PathJoinSubstitution([
                pkg_controller,
                'config',
                'turtlebot4_sim_control.yaml',
            ]),
        ),
    ]

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                pkg_turtlebot4,
                'launch',
                'sim.launch.py',
            ])
        ]),
        launch_arguments=[
            ('world', LaunchConfiguration('world')),
            ('model', model),
        ],
    )

    ld = LaunchDescription(arguments)
    ld.add_action(simulator)
    ld.add_action(robot_group)
    ld.add_action(optional_include(
        localization,
        [('namespace', namespace), ('use_sim_time', use_sim_time)],
        LaunchConfiguration('localization'),
    ))
    ld.add_action(optional_include(
        slam,
        [('namespace', namespace), ('use_sim_time', use_sim_time)],
        LaunchConfiguration('slam'),
    ))
    ld.add_action(optional_include(
        nav2,
        [('namespace', namespace), ('use_sim_time', use_sim_time)],
        LaunchConfiguration('nav2'),
    ))
    ld.add_action(optional_include(
        rviz,
        [('namespace', namespace), ('use_sim_time', use_sim_time)],
        LaunchConfiguration('rviz'),
    ))
    return ld
