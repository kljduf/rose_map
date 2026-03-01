from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rose_map_node = Node(
        package="rose_map",
        executable="rose_map_node",
        name="rose_map_node",
        namespace="red_standard_robot1",
        output="screen",
        parameters=[
            PathJoinSubstitution(
                [
                    FindPackageShare("rose_map"),
                    "config",
                    "rose_map.yaml",
                ]
            )
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static')
        ],
    )

    return LaunchDescription([rose_map_node])
