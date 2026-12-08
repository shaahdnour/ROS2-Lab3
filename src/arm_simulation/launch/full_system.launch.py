import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node


def generate_launch_description():

    simulation_path = get_package_share_directory(
        'arm_simulation'
    )

    simulation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                simulation_path,
                'launch',
                'simulation.launch.py'
            )

        )

    )

    gui = Node(

        package='arm_controller',

        executable='arm_gui',

        name='arm_gui',

        output='screen',

        parameters=[{
            'use_sim_time': True
        }]

    )

    return LaunchDescription([

        simulation,

        gui

    ])

