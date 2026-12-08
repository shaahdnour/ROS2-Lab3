import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    # Locate Assignment 2 simulation package

    pkg_share = get_package_share_directory(
        'arm_autonomous_simulation'
    )

    ros_gz_sim_share = get_package_share_directory(
        'ros_gz_sim'
    )

    # Locate simulation files

    xacro_file = os.path.join(
        pkg_share,
        'urdf',
        'autonomous_arm.urdf.xacro'
    )

    controllers_file = os.path.join(
        pkg_share,
        'config',
        'arm_controllers.yaml'
    )

    world_file = os.path.join(
        pkg_share,
        'worlds',
        'arm_world.sdf'
    )

    rviz_file = os.path.join(
        pkg_share,
        'config',
        'simulation_display.rviz'
    )

    # Generate robot description

    robot_description = xacro.process_file(
        xacro_file,
        mappings={
            'controllers_file': controllers_file
        }
    ).toxml()

    # Start Gazebo using Ogre rendering engine

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_share,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': (
                f'-r --render-engine ogre {world_file}'
            )
        }.items()
    )

    # Publish robot description and transforms

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    # Bridge simulation clock to ROS

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    # Spawn Assignment 2 robot

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'autonomous_robotic_arm',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.0'
        ],
        output='screen'
    )

    # Joint state broadcaster

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '120'
        ],
        output='screen'
    )

    # Four-joint arm controller

    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    # Independent gripper controller

    gripper_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    # RViz visualization

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{
            'use_sim_time': True
        }],
        output='screen'
    )

    # Start controllers in sequence

    start_joint_states = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster]
        )
    )

    start_arm_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[arm_controller]
        )
    )

    start_gripper_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_controller,
            on_exit=[gripper_controller]
        )
    )

    return LaunchDescription([

        start_joint_states,
        start_arm_controller,
        start_gripper_controller,

        gazebo,
        robot_state_publisher,
        clock_bridge,
        spawn_robot,
        rviz

    ])
