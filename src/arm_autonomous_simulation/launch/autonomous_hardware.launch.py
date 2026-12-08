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

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # ==========================================
    # HARDWARE CONFIGURATION
    # ==========================================

    port = LaunchConfiguration('port')
    dry_run = LaunchConfiguration('dry_run')

    direction1 = LaunchConfiguration('servo1_direction')
    direction2 = LaunchConfiguration('servo2_direction')

    offset1 = LaunchConfiguration('servo1_offset')
    offset2 = LaunchConfiguration('servo2_offset')

    # ==========================================
    # ASSIGNMENT 2 AUTONOMOUS SYSTEM
    # ==========================================

    simulation_package = get_package_share_directory(
        'arm_autonomous_simulation'
    )

    autonomous_system = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                simulation_package,
                'launch',
                'autonomous_system.launch.py'
            )

        )

    )

    # ==========================================
    # SERIAL HARDWARE BRIDGE
    # ==========================================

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

            'servo1_offset': ParameterValue(
                offset1,
                value_type=float
            ),

            'servo2_offset': ParameterValue(
                offset2,
                value_type=float
            ),

            'min_angle': 0,

            'max_angle': 180,

            'use_sim_time': False

        }]

    )

    # ==========================================
    # COMPLETE LAUNCH DESCRIPTION
    # ==========================================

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

        DeclareLaunchArgument(
            'servo1_offset',
            default_value='90.0'
        ),

        DeclareLaunchArgument(
            'servo2_offset',
            default_value='90.0'
        ),

        autonomous_system,

        hardware_bridge

    ])
