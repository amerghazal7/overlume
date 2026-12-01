# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Amer Ghazal

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="overlume_ros",
            executable="overlume_node",
            name="overlume_node",
            output="screen",
            parameters=[{
                "cloud_topic": "/points",
                "grid_topic": "/ogm",
                "path_topic": "/path",
                "image_topic": "/rendering/image",
                "map_frame": "map",
                "base_frame": "base_link",
                "width": 640,
                "height": 360,
                "fps": 10.0,
                "theme": "dark_adas",
            }],
        ),
    ])
