import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node


def generate_launch_description():

    # ======================================
    # LOCATE SIMULATION PACKAGE
    # ======================================

    simulation_package = (
        get_package_share_directory(
            'arm_autonomous_simulation'
        )
    )

    # ======================================
    # LOCATE EXISTING SIMULATION LAUNCH
    # ======================================

    simulation_launch_path = os.path.join(
        simulation_package,
        'launch',
        'autonomous_simulation.launch.py'
    )

    # ======================================
    # START COMPLETE SIMULATION
    # ======================================

    simulation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            simulation_launch_path
        )

    )

    # ======================================
    # START PICK-AND-PLACE ACTION SERVER
    # ======================================

    action_server = Node(

        package='arm_autonomy',

        executable='pick_and_place_server',

        name='pick_and_place_server',

        output='screen',

        parameters=[
            {
                'use_sim_time': True
            }
        ]

    )

    # ======================================
    # RETURN COMPLETE LAUNCH DESCRIPTION
    # ======================================

    return LaunchDescription([

        simulation,

        action_server

    ])

