import os
import xacro

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler
)

from launch.event_handlers import OnProcessExit

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node


def generate_launch_description():

    # Locate installed packages

    simulation_path = get_package_share_directory(
        'arm_simulation'
    )

    gazebo_path = get_package_share_directory(
        'ros_gz_sim'
    )

    # Locate project files

    world_path = os.path.join(
        simulation_path,
        'worlds',
        'arm_world.sdf'
    )

    xacro_path = os.path.join(
        simulation_path,
        'urdf',
        'robot_arm_sim.urdf.xacro'
    )

    controllers_path = os.path.join(
        simulation_path,
        'config',
        'arm_controllers.yaml'
    )

    rviz_path = os.path.join(
        simulation_path,
        'config',
        'simulation_display.rviz'
    )

    # Generate the robot description

    robot_description = xacro.process_file(
        xacro_path,
        mappings={
            'controllers_file': controllers_path
        }
    ).toxml()

    # Robot State Publisher

    robot_state_publisher = Node(

        package='robot_state_publisher',

        executable='robot_state_publisher',

        name='robot_state_publisher',

        output='screen',

        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]

    )

    # Start Gazebo using Ogre

    gazebo = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                gazebo_path,
                'launch',
                'gz_sim.launch.py'
            )

        ),

        launch_arguments={

            'gz_args':
                '-r ' + world_path +
                ' --render-engine ogre'

        }.items()

    )

    # Bridge simulation time

    clock_bridge = Node(

        package='ros_gz_bridge',

        executable='parameter_bridge',

        name='clock_bridge',

        output='screen',

        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ]

    )

    # Spawn the robot from robot_description

    spawn_robot = Node(

        package='ros_gz_sim',

        executable='create',

        output='screen',

        arguments=[

            '-world', 'arm_world',

            '-name', 'robotic_arm',

            '-topic', '/robot_description',

            '-x', '0',

            '-y', '0',

            '-z', '0'

        ]

    )

    # Activate Joint State Broadcaster

    joint_state_broadcaster = Node(

        package='controller_manager',

        executable='spawner',

        output='screen',

        arguments=[

            'joint_state_broadcaster',

            '--controller-manager',
            '/controller_manager',

            '--controller-manager-timeout',
            '120'

        ]

    )

    # Activate Joint Trajectory Controller

    arm_controller = Node(

        package='controller_manager',

        executable='spawner',

        output='screen',

        arguments=[

            'arm_controller',

            '--controller-manager',
            '/controller_manager',

            '--controller-manager-timeout',
            '120'

        ]

    )

    # Start RViz2

    rviz = Node(

        package='rviz2',

        executable='rviz2',

        name='rviz2',

        output='screen',

        arguments=['-d', rviz_path],

        parameters=[{
            'use_sim_time': True
        }]

    )

    # Start broadcaster after robot spawning

    start_broadcaster = RegisterEventHandler(

        OnProcessExit(

            target_action=spawn_robot,

            on_exit=[joint_state_broadcaster]

        )

    )

    # Start arm controller after broadcaster

    start_arm_controller = RegisterEventHandler(

        OnProcessExit(

            target_action=joint_state_broadcaster,

            on_exit=[arm_controller]

        )

    )

    # Open RViz after controller setup

    start_rviz = RegisterEventHandler(

        OnProcessExit(

            target_action=arm_controller,

            on_exit=[rviz]

        )

    )

    return LaunchDescription([

        start_broadcaster,

        start_arm_controller,

        start_rviz,

        robot_state_publisher,

        gazebo,

        clock_bridge,

        spawn_robot

    ])
