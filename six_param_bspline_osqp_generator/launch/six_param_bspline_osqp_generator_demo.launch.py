from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    package_share = get_package_share_directory("six_param_bspline_osqp_generator")
    params_file = os.path.join(
        package_share,
        "params",
        "six_param_bspline_osqp_generator_demo.yaml",
    )

    return LaunchDescription([
        Node(
            package="six_param_bspline_osqp_generator",
            executable="six_param_bspline_osqp_generator_demo",
            name="six_param_bspline_osqp_generator_demo",
            output="screen",
            parameters=[params_file],
        ),
    ])
