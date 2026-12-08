import time

import numpy as np

import rclpy

from rclpy.node import Node

from arm_autonomy.arm_motion import ArmMotion


class ArmMotionTest(Node):

    def __init__(self):

        super().__init__('arm_motion_test')

        self.arm = ArmMotion(self)

        self.targets = [

            [0.25, 0.0, 0.20],

            [0.25, 0.05, 0.20],

            [0.20, 0.10, 0.05],

            [0.308, 0.0, 0.171]

        ]

        self.target_index = 0

        self.state = 'WAITING'

        self.finished = False

        self.success = False

        self.start_time = time.monotonic()

        self.motion_start_time = None

        self.timeout = 30.0

        self.stable_count = 0

        self.timer = self.create_timer(
            0.5,
            self.update
        )

        self.get_logger().info(
            'Arm motion test started'
        )


    def fail(self, reason):

        self.get_logger().error(reason)

        if self.arm.is_ready():

            self.arm.hold_position()

        self.finished = True

        self.success = False

        print('\nARM MOTION TEST FAILED')


    def update(self):

        if self.finished:
            return

        # Wait for controller and feedback

        if self.state == 'WAITING':

            if (
                time.monotonic()
                - self.start_time
                > self.timeout
            ):

                self.fail(
                    'Robot readiness timeout'
                )

                return

            if not self.arm.is_ready():

                print('Waiting for robot...')

                return

            print('\nRobot is ready.')

            print(
                'Current TCP (mm):',
                np.round(
                    self.arm.get_current_position()
                    * 1000,
                    3
                )
            )

            self.state = 'SEND'

            return

        # Send next target

        if self.state == 'SEND':

            target = self.targets[
                self.target_index
            ]

            print('\n' + '=' * 50)

            print(
                'Target number:',
                self.target_index + 1
            )

            print(
                'Target position (mm):',
                np.array(target) * 1000
            )

            if not self.arm.move_to_position(
                target
            ):

                self.fail(
                    'Movement command failed'
                )

                return

            print(
                'Commanded joint angles (deg):',
                np.round(
                    np.degrees(
                        self.arm.commanded_angles
                    ),
                    3
                )
            )

            self.motion_start_time = (
                time.monotonic()
            )

            self.stable_count = 0

            self.state = 'MOVING'

            return

        # Monitor movement

        if self.state == 'MOVING':

            if not self.arm.feedback_is_fresh():

                self.fail(
                    'Joint state feedback lost'
                )

                return

            distance = (
                self.arm.distance_to_target_mm()
            )

            joint_error = (
                self.arm.joint_error_deg()
            )

            print(
                f'Distance: {distance:.3f} mm'
                f' | Joint error: '
                f'{joint_error:.3f} deg'
            )

            if (
                self.arm.has_arrived()
                and self.arm.is_settled()
            ):

                self.stable_count += 1

            else:

                self.stable_count = 0

            if self.stable_count >= 3:

                print('\nTARGET REACHED')

                print(
                    'Actual TCP (mm):',
                    np.round(
                        self.arm.get_current_position()
                        * 1000,
                        3
                    )
                )

                print(
                    f'Final error: '
                    f'{distance:.6f} mm'
                )

                print('Target test: PASSED')

                self.target_index += 1

                if self.target_index >= len(
                    self.targets
                ):

                    self.state = 'UNREACHABLE'

                else:

                    self.state = 'SEND'

                return

            if (
                time.monotonic()
                - self.motion_start_time
                > self.timeout
            ):

                self.fail(
                    'Movement timeout'
                )

                return

        # Verify unreachable target rejection

        if self.state == 'UNREACHABLE':

            print('\n' + '=' * 50)

            print('Testing unreachable target')

            result = self.arm.move_to_position(
                [1.0, 0.0, 0.2]
            )

            if result:

                self.fail(
                    'Unreachable target accepted'
                )

                return

            print(
                'Unreachable target correctly rejected'
            )

            print('\n' + '=' * 50)

            print('ALL ARM MOTION TESTS PASSED')

            self.finished = True

            self.success = True


def main(args=None):

    rclpy.init(args=args)

    node = ArmMotionTest()

    exit_code = 1

    try:

        while rclpy.ok() and not node.finished:

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

        if node.success:

            exit_code = 0

    except KeyboardInterrupt:

        if rclpy.ok() and node.arm.is_ready():

            node.arm.hold_position()

            rclpy.spin_once(
                node,
                timeout_sec=0.2
            )

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':

    raise SystemExit(main())

