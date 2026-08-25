# Copyright 2026 Elijah Potter
# Licensed under the Apache License, Version 2.0

"""Launch the safety supervisor with its default parameter file."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(get_package_share_directory('safety_supervisor'))
    parameters = package_share / 'config' / 'safety.yaml'

    return LaunchDescription(
        [
            Node(
                package='safety_supervisor',
                executable='safety_supervisor_node',
                name='safety_supervisor',
                output='screen',
                parameters=[str(parameters)],
            )
        ]
    )
