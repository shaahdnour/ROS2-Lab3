import time

import numpy as np

import rclpy

from rclpy.node import Node

from arm_autonomy.gripper_control import (
    GripperControl
)


class GripperControlTest(Node):

    def __init__(self):

        super().__init__('gripper_control_test')

        self.gripper = GripperControl(self)

        # Test sequence

        self.tests = [

            ('Fully open', 100.0),

            ('Fully closed', 0.0),

            ('Half open', 50.0),

            ('Quarter open', 25.0),

            ('Fully closed again', 0.0),

            ('Return to fully open', 100.0)

        ]

        self.test_index = 0

        self.state = 'WAITING'

        self.finished = False

        self.success = False

        self.start_time = time.monotonic()

        self.motion_start_time = None

        self.timeout = 15.0

        self.stable_count = 0

        self.required_stable_count = 3

        self.timer = self.create_timer(

            0.5,

            self.update

        )

        self.get_logger().info(
            'Gripper control test started'
        )


    # ======================================
    # HANDLE TEST FAILURE
    # ======================================

    def fail(self, reason):

        self.get_logger().error(reason)

        if self.gripper.is_ready():

            self.gripper.hold_position()

        self.finished = True

        self.success = False

        print('\nGRIPPER CONTROL TEST FAILED')


    # ======================================
    # SEND NEXT TEST COMMAND
    # ======================================

    def send_next_command(self):

        name, percentage = self.tests[
            self.test_index
        ]

        print('\n' + '=' * 55)

        print(
            'Test number:',
            self.test_index + 1
        )

        print('Test:', name)

        print(
            'Requested opening:',
            percentage,
            '%'
        )

        if percentage == 100.0:

            result = self.gripper.open_gripper()

        elif percentage == 0.0:

            result = self.gripper.close_gripper()

        else:

            result = self.gripper.set_opening(
                percentage
            )

        if not result:

            self.fail(
                'Gripper command failed'
            )

            return

        print(

            'Commanded finger positions (mm):',

            np.round(

                self.gripper.commanded_positions

                * 1000.0,

                3

            )

        )

        self.motion_start_time = (
            time.monotonic()
        )

        self.stable_count = 0

        self.state = 'MOVING'


    # ======================================
    # MONITOR GRIPPER MOVEMENT
    # ======================================

    def monitor_movement(self):

        if not self.gripper.feedback_is_fresh():

            self.fail(
                'Gripper feedback lost'
            )

            return

        current = (
            self.gripper.get_current_positions()
        )

        error = (
            self.gripper.position_error_mm()
        )

        width = (
            self.gripper.get_opening_width_mm()
        )

        if (

            current is None

            or error is None

            or width is None

        ):

            self.fail(
                'Gripper feedback unavailable'
            )

            return

        print(

            'Finger positions (mm):',

            np.round(current * 1000.0, 3),

            f'| Error: {error:.3f} mm',

            f'| Opening: {width:.3f} mm'

        )

        arrived = self.gripper.has_arrived()

        settled = self.gripper.is_settled()

        name, percentage = self.tests[
            self.test_index
        ]

        if percentage == 100.0:

            arrived = (

                arrived

                and self.gripper.is_open()

            )

        elif percentage == 0.0:

            arrived = (

                arrived

                and self.gripper.is_closed()

            )

        if arrived and settled:

            self.stable_count += 1

        else:

            self.stable_count = 0

        if (

            self.stable_count

            >= self.required_stable_count

        ):

            print('\nGRIPPER TARGET REACHED')

            print(
                f'Final opening: {width:.3f} mm'
            )

            print(
                f'Final position error: {error:.6f} mm'
            )

            print(
                'Fully open:',
                self.gripper.is_open()
            )

            print(
                'Fully closed:',
                self.gripper.is_closed()
            )

            print('Test: PASSED')

            self.test_index += 1

            if self.test_index >= len(self.tests):

                self.state = 'INVALID_TEST'

            else:

                self.state = 'SEND'

            return

        elapsed = (

            time.monotonic()

            - self.motion_start_time

        )

        if elapsed > self.timeout:

            self.fail(
                'Gripper movement timed out'
            )


    # ======================================
    # TEST INVALID COMMAND REJECTION
    # ======================================

    def test_invalid_commands(self):

        print('\n' + '=' * 55)

        print('Testing invalid gripper commands')

        invalid_commands = [

            [-0.005, -0.005],

            [0.030, 0.030]

        ]

        for command in invalid_commands:

            result = (
                self.gripper.publish_trajectory(
                    command
                )
            )

            if result:

                self.fail(
                    'Invalid joint command accepted'
                )

                return

            print(
                'Correctly rejected:',
                command
            )

        for percentage in [-10.0, 110.0]:

            result = (
                self.gripper.set_opening(
                    percentage
                )
            )

            if result:

                self.fail(
                    'Invalid percentage accepted'
                )

                return

            print(
                'Correctly rejected:',
                percentage,
                '%'
            )

        print('\nInvalid command tests: PASSED')

        print('\n' + '=' * 55)

        print('ALL GRIPPER CONTROL TESTS PASSED')

        self.finished = True

        self.success = True


    # ======================================
    # TEST STATE MACHINE
    # ======================================

    def update(self):

        if self.finished:

            return

        if self.state == 'WAITING':

            if (

                time.monotonic()

                - self.start_time

                > self.timeout

            ):

                self.fail(
                    'Gripper readiness timeout'
                )

                return

            if not self.gripper.is_ready():

                print('Waiting for gripper...')

                return

            print('\nGripper is ready.')

            print(

                'Initial finger positions (mm):',

                np.round(

                    self.gripper.get_current_positions()

                    * 1000.0,

                    3

                )

            )

            self.state = 'SEND'

            return

        if self.state == 'SEND':

            self.send_next_command()

            return

        if self.state == 'MOVING':

            self.monitor_movement()

            return

        if self.state == 'INVALID_TEST':

            self.test_invalid_commands()


def main(args=None):

    rclpy.init(args=args)

    node = GripperControlTest()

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

        if rclpy.ok() and node.gripper.is_ready():

            node.gripper.hold_position()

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

