from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory(
        "hermite_quintic_bspline_osqp_generator")
    params_file = os.path.join(
        package_share,
        "params",
        "hermite_quintic_bspline_osqp_generator_demo.yaml",
    )

    return LaunchDescription([
        Node(
            package="hermite_quintic_bspline_osqp_generator",
            executable="hermite_quintic_bspline_osqp_generator_demo",
            name="hermite_quintic_bspline_osqp_generator_demo",
            output="screen",
            parameters=[params_file],
        ),
    ])
