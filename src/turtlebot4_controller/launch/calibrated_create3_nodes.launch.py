"""Launch Create 3 nodes with the project-owned simulator calibration."""

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node


def generate_launch_description():
    """Create the Create 3 node graph using the calibrated control YAML."""
    pkg_common = get_package_share_directory('irobot_create_common_bringup')

    namespace = LaunchConfiguration('namespace')
    control_params_file = LaunchConfiguration('control_params_file')

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '-c',
            'controller_manager',
            '--controller-manager-timeout',
            '30',
        ],
        output='screen',
    )
    diffdrive_controller = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        parameters=[control_params_file],
        arguments=[
            'diffdrive_controller',
            '-c',
            'controller_manager',
            '--controller-manager-timeout',
            '30',
        ],
        output='screen',
    )

    hazards = Node(
        package='irobot_create_nodes',
        name='hazards_vector_publisher',
        executable='hazards_vector_publisher',
        parameters=[
            PathJoinSubstitution([pkg_common, 'config', 'hazard_vector_params.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )
    ir_intensity = Node(
        package='irobot_create_nodes',
        name='ir_intensity_vector_publisher',
        executable='ir_intensity_vector_publisher',
        parameters=[
            PathJoinSubstitution([pkg_common, 'config', 'ir_intensity_vector_params.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )
    motion_control = Node(
        package='irobot_create_nodes',
        name='motion_control',
        executable='motion_control',
        parameters=[{'use_sim_time': True, 'safety_override': 'backup_only'}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        output='screen',
    )
    wheel_status = Node(
        package='irobot_create_nodes',
        name='wheel_status_publisher',
        executable='wheel_status_publisher',
        parameters=[
            PathJoinSubstitution([pkg_common, 'config', 'wheel_status_params.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )
    mock_topics = Node(
        package='irobot_create_nodes',
        name='mock_publisher',
        executable='mock_publisher',
        parameters=[
            PathJoinSubstitution([pkg_common, 'config', 'mock_params.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )
    robot_state = Node(
        package='irobot_create_nodes',
        name='robot_state',
        executable='robot_state',
        parameters=[
            PathJoinSubstitution([pkg_common, 'config', 'robot_state_params.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )
    kidnap_estimator = Node(
        package='irobot_create_nodes',
        name='kidnap_estimator_publisher',
        executable='kidnap_estimator_publisher',
        parameters=[
            PathJoinSubstitution([pkg_common, 'config', 'kidnap_estimator_params.yaml']),
            {'use_sim_time': True},
        ],
        output='screen',
    )
    ui_manager = Node(
        package='irobot_create_nodes',
        name='ui_mgr',
        executable='ui_mgr',
        parameters=[
            PathJoinSubstitution([pkg_common, 'config', 'ui_mgr_params.yaml']),
            {'use_sim_time': True},
            {'gazebo': 'ignition'},
        ],
        output='screen',
    )

    ld = LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('control_params_file'),
        joint_state_broadcaster,
        RegisterEventHandler(
            OnProcessExit(
                target_action=joint_state_broadcaster,
                on_exit=[diffdrive_controller],
            )
        ),
        hazards,
        ir_intensity,
        motion_control,
        wheel_status,
        mock_topics,
        robot_state,
        kidnap_estimator,
        ui_manager,
    ])
    return ld
