from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('turtlebot4_controller')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_config = PathJoinSubstitution([
        package_share,
        'rviz',
        'lidar_visualization.rviz',
    ])

    lidar_processor = Node(
        package='turtlebot4_controller',
        executable='lidar_processor',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        lidar_processor,
        rviz,
    ])
