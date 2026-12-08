import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch.substitutions import (
    LaunchConfiguration
)

from launch_ros.actions import Node

from launch_ros.parameter_descriptions import (
    ParameterValue
)


def generate_launch_description():

    # ======================================
    # LAUNCH ARGUMENTS
    # ======================================

    port = LaunchConfiguration('port')

    dry_run = LaunchConfiguration('dry_run')

    direction1 = LaunchConfiguration(
        'servo1_direction'
    )

    direction2 = LaunchConfiguration(
        'servo2_direction'
    )

    # ======================================
    # EXISTING ASSIGNMENT 1 SIMULATION
    # ======================================

    simulation_path = get_package_share_directory(
        'arm_simulation'
    )

    simulation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                simulation_path,
                'launch',
                'full_system.launch.py'
            )

        )

    )

    # ======================================
    # HARDWARE BRIDGE
    # ======================================

    hardware_bridge = Node(

        package='arm_hardware',

        executable='serial_bridge',

        name='serial_bridge',

        output='screen',

        parameters=[{

            'port': port,

            'baud_rate': 115200,

            'dry_run': ParameterValue(
                dry_run,
                value_type=bool
            ),

            'servo1_direction': ParameterValue(
                direction1,
                value_type=int
            ),

            'servo2_direction': ParameterValue(
                direction2,
                value_type=int
            ),

            'servo1_offset': 90.0,

            'servo2_offset': 90.0,

            'min_angle': 0,

            'max_angle': 180,

            'use_sim_time': False

        }]

    )

    # ======================================
    # COMPLETE SYSTEM
    # ======================================

    return LaunchDescription([

        DeclareLaunchArgument(

            'port',

            default_value='/dev/ttyUSB0'

        ),

        DeclareLaunchArgument(

            'dry_run',

            default_value='true'

        ),

        DeclareLaunchArgument(

            'servo1_direction',

            default_value='1'

        ),

        DeclareLaunchArgument(

            'servo2_direction',

            default_value='1'

        ),

        simulation,

        hardware_bridge

    ])

