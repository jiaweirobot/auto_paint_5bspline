from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("control_point_gennerator")
    params_file = os.path.join(
        package_share,
        "params",
        "control_point_gennerator_test.yaml",
    )

    return LaunchDescription([
        Node(
            package="control_point_gennerator",
            executable="control_point_gennerator_test",
            name="control_point_gennerator_test",
            output="screen",
            parameters=[params_file],
        ),
    ])
