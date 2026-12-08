import argparse
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from sensor_msgs.msg import JointState

from trajectory_msgs.msg import (
    JointTrajectory,
    JointTrajectoryPoint
)

from arm_autonomy.forward_kinematics import (
    get_position
)

from arm_autonomy.inverse_kinematics import (
    inverse_kinematics,
    within_joint_limits
)


class IKVerification(Node):

    def __init__(self, target):

        super().__init__('ik_verification')

        self.target = np.asarray(
            target,
            dtype=float
        )

        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        self.current_angles = None

        self.commanded_angles = None

        self.last_joint_state_time = None

        self.command_sent = False

        self.finished = False

        self.success = False

        self.start_time = None

        self.wait_start = time.monotonic()

        self.arrival_tolerance_mm = 2.0

        self.joint_tolerance_deg = 0.5

        self.trajectory_duration = 5

        self.timeout = 20.0

        self.stable_count = 0

        self.required_stable_count = 3

        # Trajectory publisher

        self.publisher = self.create_publisher(

            JointTrajectory,

            '/arm_controller/joint_trajectory',

            10

        )

        # Joint state subscriber

        self.subscription = self.create_subscription(

            JointState,

            '/joint_states',

            self.joint_state_callback,

            10

        )

        # Periodic monitoring timer

        self.timer = self.create_timer(

            0.5,

            self.update

        )

        self.get_logger().info(

            'Practical IK verification started'

        )

        print('\nTarget position (m):', self.target)

        print(
            'Target position (mm):',
            self.target * 1000
        )


    def joint_state_callback(self, msg):

        joint_map = dict(

            zip(msg.name, msg.position)

        )

        if not all(

            name in joint_map

            for name in self.joint_names

        ):

            return

        angles = np.array([

            joint_map[name]

            for name in self.joint_names

        ])

        if not np.all(np.isfinite(angles)):

            return

        self.current_angles = angles

        self.last_joint_state_time = time.monotonic()


    def send_trajectory(self):

        if self.current_angles is None:

            return

        print('\n' + '=' * 55)

        print('CALCULATING INVERSE KINEMATICS')

        print(

            'Current angles (deg):',

            np.round(

                np.degrees(self.current_angles),

                3

            )

        )

        q = inverse_kinematics(

            self.target,

            self.current_angles

        )

        if q is None:

            self.get_logger().error(

                'No valid IK solution found.'

            )

            print(

                'No movement command was published.'

            )

            self.finished = True

            return

        if not within_joint_limits(q):

            self.get_logger().error(

                'IK solution violates joint limits.'

            )

            self.finished = True

            return

        self.commanded_angles = q

        predicted_position = get_position(q)

        predicted_error = (

            np.linalg.norm(

                predicted_position - self.target

            ) * 1000

        )

        print(

            'Calculated angles (rad):',

            np.round(q, 6)

        )

        print(

            'Calculated angles (deg):',

            np.round(np.degrees(q), 3)

        )

        print(

            'Predicted TCP (mm):',

            np.round(

                predicted_position * 1000,

                3

            )

        )

        print(

            f'Predicted error: '

            f'{predicted_error:.6f} mm'

        )

        # Create trajectory message

        trajectory = JointTrajectory()

        trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()

        point.positions = q.tolist()

        point.time_from_start.sec = (

            self.trajectory_duration

        )

        point.time_from_start.nanosec = 0

        trajectory.points = [point]

        # Publish trajectory

        self.publisher.publish(trajectory)

        self.command_sent = True

        self.start_time = time.monotonic()

        print('\nTrajectory published successfully.')

        print('Monitoring robot movement...')


    def update(self):

        if self.finished:

            return

        if not self.command_sent:

            if (

                time.monotonic() - self.wait_start

                > self.timeout

            ):

                self.get_logger().error(

                    'Timed out waiting for robot.'

                )

                self.finished = True

                return

            if self.current_angles is None:

                self.get_logger().info(

                    'Waiting for joint states...'

                )

                return

            if (

                time.monotonic()

                - self.last_joint_state_time

                > 2.0

            ):

                self.get_logger().warning(

                    'Waiting for fresh joint states...'

                )

                return

            if self.publisher.get_subscription_count() == 0:

                self.get_logger().info(

                    'Waiting for arm controller...'

                )

                return

            self.send_trajectory()

            return

        # Check for missing joint feedback

        if (

            time.monotonic()

            - self.last_joint_state_time

            > 2.0

        ):

            self.get_logger().error(

                'Joint state feedback lost.'

            )

            self.finished = True

            return

        # Calculate actual simulated TCP

        actual_position = get_position(

            self.current_angles

        )

        error_mm = (

            np.linalg.norm(

                self.target - actual_position

            ) * 1000

        )

        joint_error_deg = float(

            np.max(

                np.abs(

                    np.degrees(

                        self.commanded_angles

                        - self.current_angles

                    )

                )

            )

        )

        elapsed = (

            time.monotonic() - self.start_time

        )

        print('\n' + '-' * 55)

        print(

            f'Elapsed time: {elapsed:.2f} s'

        )

        print(

            'Actual TCP (mm):',

            np.round(

                actual_position * 1000,

                3

            )

        )

        print(

            f'Position error: {error_mm:.3f} mm'

        )

        print(

            f'Max joint error: '

            f'{joint_error_deg:.3f} deg'

        )

        # Check arrival

        if (

            error_mm <= self.arrival_tolerance_mm

            and

            joint_error_deg <= self.joint_tolerance_deg

        ):

            self.stable_count += 1

        else:

            self.stable_count = 0

        if (

            self.stable_count

            >= self.required_stable_count

        ):

            print('\n' + '=' * 55)

            print('TARGET REACHED')

            print(

                'Target TCP (mm):',

                np.round(self.target * 1000, 3)

            )

            print(

                'Actual TCP (mm):',

                np.round(actual_position * 1000, 3)

            )

            print(

                f'Final position error: '

                f'{error_mm:.6f} mm'

            )

            print(

                'Final joint angles (deg):',

                np.round(

                    np.degrees(self.current_angles),

                    3

                )

            )

            print('PRACTICAL IK TEST: PASSED')

            self.success = True

            self.finished = True

            return

        # Check timeout

        if elapsed > self.timeout:

            self.get_logger().error(

                'Target arrival timed out.'

            )

            print('PRACTICAL IK TEST: FAILED')

            self.finished = True


def main(args=None):

    rclpy.init(args=args)

    parser = argparse.ArgumentParser(

        description='Practical IK verification'

    )

    parser.add_argument('x', type=float)

    parser.add_argument('y', type=float)

    parser.add_argument('z', type=float)

    cli_args = remove_ros_args(args=args)

    parsed = parser.parse_args(cli_args[1:])

    target = [

        parsed.x,

        parsed.y,

        parsed.z

    ]

    node = IKVerification(target)

    try:

        while rclpy.ok() and not node.finished:

            rclpy.spin_once(

                node,

                timeout_sec=0.1

            )

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()

