from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arguments = {
        "server_address": "qtm-pc",
        "server_base_port": "22222",
        "frame_rate": "0",
        "max_accel": "10.0",
        "publish_tf": "true",
        "track_6_dofs": "true",
        "track_labeled_markers": "false",
        "track_unlabeled_markers": "false",
        "fixed_frame_id": "mocap",
        "udp_port": "0",
        "qtm_protocol_version": "18",
    }
    declarations = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in arguments.items()
    ]
    parameters = {name: LaunchConfiguration(name) for name in arguments}
    parameters["model_list"] = []
    return LaunchDescription(declarations + [
        Node(
            package="mocap_qualisys",
            executable="mocap_qualisys_node",
            name="qualisys",
            output="screen",
            parameters=[parameters],
        )
    ])
