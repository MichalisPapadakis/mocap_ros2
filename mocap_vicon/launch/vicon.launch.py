from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arguments = {
        "server_address": "",
        "frame_rate": "100",
        "max_accel": "10.0",
        "publish_tf": "false",
        "fixed_frame_id": "mocap",
    }
    declarations = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in arguments.items()
    ]
    parameters = {name: LaunchConfiguration(name) for name in arguments}
    parameters["model_list"] = []
    return LaunchDescription(declarations + [
        Node(
            package="mocap_vicon",
            executable="mocap_vicon_node",
            name="vicon",
            output="screen",
            parameters=[parameters],
        )
    ])
