import threading
import time

import numpy as np
import rclpy

from rclpy.node import Node

from rclpy.action import (
    ActionServer,
    GoalResponse,
    CancelResponse
)

from rclpy.callback_groups import ReentrantCallbackGroup

from rclpy.executors import (
    MultiThreadedExecutor,
    ExternalShutdownException
)

from arm_interfaces.action import PickAndPlace

from arm_autonomy.arm_motion import ArmMotion
from arm_autonomy.gripper_control import GripperControl

from arm_autonomy.inverse_kinematics import (
    inverse_kinematics
)


class PickAndPlaceServer(Node):

    # Official assignment status codes

    MOVING_TO_PICK = 0
    GRIPPING = 1
    MOVING_TO_DROP = 2
    DROPPING = 3

    def __init__(self):

        super().__init__('pick_and_place_server')

        # Reusable control modules

        self.arm = ArmMotion(self)
        self.gripper = GripperControl(self)

        # Goal management

        self.goal_lock = threading.Lock()
        self.goal_active = False
        self.stop_event = threading.Event()

        # Execution parameters

        self.readiness_timeout = 15.0
        self.arm_timeout = 30.0
        self.gripper_timeout = 15.0

        self.monitor_interval = 0.2

        # Continuous settling requirements

        self.arm_settling_time = 1.5
        self.gripper_settling_time = 1.5

        # Allow concurrent action callbacks

        self.action_callback_group = (
            ReentrantCallbackGroup()
        )

        self.action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.action_callback_group
        )

        self.get_logger().info(
            'Pick-and-place action server initialized'
        )

        self.get_logger().info(
            'Action name: /pick_and_place'
        )

        self.get_logger().info(
            'B16.9 continuous settling mode'
        )

        self.get_logger().info(
            'Arm settling time: 1.5 seconds'
        )

        self.get_logger().info(
            'Gripper settling time: 1.5 seconds'
        )

        self.get_logger().info(
            'Waiting for pick-and-place goals'
        )

    # ======================================
    # GET ROS CLOCK TIME
    # ======================================

    def clock_seconds(self):

        return (
            self.get_clock().now().nanoseconds
            / 1_000_000_000.0
        )

    # ======================================
    # EXTRACT CARTESIAN POSITION
    # ======================================

    def extract_position(self, pose):

        return np.array([
            pose.position.x,
            pose.position.y,
            pose.position.z
        ], dtype=float)

    # ======================================
    # VALIDATE POSITION
    # ======================================

    def position_is_valid(self, position):

        target = np.asarray(
            position,
            dtype=float
        )

        return bool(
            target.shape == (3,)
            and np.all(np.isfinite(target))
        )

    # ======================================
    # ACCEPT OR REJECT NEW GOALS
    # ======================================

    def goal_callback(self, goal_request):

        pick_position = self.extract_position(
            goal_request.pick_pose
        )

        drop_position = self.extract_position(
            goal_request.drop_pose
        )

        self.get_logger().info(
            'New pick-and-place goal received'
        )

        self.get_logger().info(
            f'Pick position (m): {pick_position.tolist()}'
        )

        self.get_logger().info(
            f'Drop position (m): {drop_position.tolist()}'
        )

        with self.goal_lock:

            if self.goal_active:

                self.get_logger().warning(
                    'Rejected: another goal is active'
                )

                return GoalResponse.REJECT

            if self.stop_event.is_set():
                return GoalResponse.REJECT

            if not self.position_is_valid(pick_position):

                self.get_logger().error(
                    'Rejected: invalid pick coordinates'
                )

                return GoalResponse.REJECT

            if not self.position_is_valid(drop_position):

                self.get_logger().error(
                    'Rejected: invalid drop coordinates'
                )

                return GoalResponse.REJECT

            self.goal_active = True

        self.get_logger().info('Goal accepted')

        return GoalResponse.ACCEPT

    # ======================================
    # HANDLE CANCELLATION
    # ======================================

    def cancel_callback(self, goal_handle):

        self.get_logger().warning(
            'Cancellation requested'
        )

        return CancelResponse.ACCEPT

    # ======================================
    # CHECK INTERRUPTION
    # ======================================

    def interrupted(self, goal_handle):

        return (
            not rclpy.ok()
            or self.stop_event.is_set()
            or goal_handle.is_cancel_requested
        )

    # ======================================
    # CHECK ROBOT READINESS
    # ======================================

    def robot_is_ready(self):

        return (
            self.arm.is_ready()
            and self.gripper.is_ready()
        )

    # ======================================
    # WAIT FOR ROBOT
    # ======================================

    def wait_for_robot(self, goal_handle):

        start = time.monotonic()

        self.get_logger().info(
            'Checking robot readiness'
        )

        while not self.interrupted(goal_handle):

            if self.robot_is_ready():

                self.get_logger().info(
                    'Arm and gripper are ready'
                )

                return True

            if (
                time.monotonic() - start
                > self.readiness_timeout
            ):

                self.get_logger().error(
                    'Robot readiness timeout'
                )

                return False

            time.sleep(self.monitor_interval)

        return False

    # ======================================
    # VALIDATE BOTH TARGETS
    # ======================================

    def validate_targets(
        self,
        pick_position,
        drop_position
    ):

        current_angles = self.arm.get_current_angles()

        if current_angles is None:
            return False

        pick_angles = inverse_kinematics(
            pick_position,
            current_angles
        )

        if pick_angles is None:

            self.get_logger().error(
                'Pick pose is unreachable'
            )

            return False

        drop_angles = inverse_kinematics(
            drop_position,
            pick_angles
        )

        if drop_angles is None:

            self.get_logger().error(
                'Drop pose is unreachable'
            )

            return False

        self.get_logger().info(
            'Both target positions are reachable'
        )

        self.get_logger().info(
            'Predicted pick angles (deg): '
            + str(
                np.round(
                    np.degrees(pick_angles), 3
                ).tolist()
            )
        )

        self.get_logger().info(
            'Predicted drop angles (deg): '
            + str(
                np.round(
                    np.degrees(drop_angles), 3
                ).tolist()
            )
        )

        return True

    # ======================================
    # PUBLISH ACTION FEEDBACK
    # ======================================

    def publish_feedback(
        self,
        goal_handle,
        status,
        distance_mm
    ):

        feedback = PickAndPlace.Feedback()

        feedback.status = int(status)

        feedback.distance = int(
            round(max(0.0, distance_mm))
        )

        goal_handle.publish_feedback(feedback)

    # ======================================
    # WAIT FOR ARM ARRIVAL AND SETTLING
    # ======================================

    def wait_for_arm(
        self,
        goal_handle,
        status
    ):

        start = time.monotonic()

        stable_since = None

        while not self.interrupted(goal_handle):

            if not self.robot_is_ready():

                self.get_logger().error(
                    'Robot feedback or controller lost'
                )

                return False

            if (
                time.monotonic() - start
                > self.arm_timeout
            ):

                self.get_logger().error(
                    'Arm movement timeout'
                )

                return False

            distance = self.arm.distance_to_target_mm()

            if distance is None:

                self.get_logger().error(
                    'Arm position unavailable'
                )

                return False

            self.publish_feedback(
                goal_handle,
                status,
                distance
            )

            stable = (
                self.arm.has_arrived()
                and self.arm.is_settled()
            )

            if stable:

                now = self.clock_seconds()

                if (
                    stable_since is None
                    or now < stable_since
                ):

                    stable_since = now

                    self.get_logger().info(
                        'Arm reached target. Settling...'
                    )

                elif (
                    now - stable_since
                    >= self.arm_settling_time
                ):

                    self.get_logger().info(
                        'Arm target reached and settled. '
                        f'Final error: {distance:.3f} mm'
                    )

                    return True

            else:

                stable_since = None

            time.sleep(self.monitor_interval)

        return False

    # ======================================
    # WAIT FOR GRIPPER ARRIVAL AND SETTLING
    # ======================================

    def wait_for_gripper(
        self,
        goal_handle,
        opening,
        status=None
    ):

        start = time.monotonic()

        stable_since = None

        while not self.interrupted(goal_handle):

            if not self.robot_is_ready():

                self.get_logger().error(
                    'Robot feedback or controller lost'
                )

                return False

            if (
                time.monotonic() - start
                > self.gripper_timeout
            ):

                self.get_logger().error(
                    'Gripper movement timeout'
                )

                return False

            if status is not None:

                self.publish_feedback(
                    goal_handle,
                    status,
                    0.0
                )

            if opening:

                arrived = self.gripper.is_open()

            else:

                arrived = self.gripper.is_closed()

            stable = (
                arrived
                and self.gripper.has_arrived()
                and self.gripper.is_settled()
            )

            if stable:

                now = self.clock_seconds()

                if (
                    stable_since is None
                    or now < stable_since
                ):

                    stable_since = now

                    self.get_logger().info(
                        'Gripper reached target. Settling...'
                    )

                elif (
                    now - stable_since
                    >= self.gripper_settling_time
                ):

                    width = (
                        self.gripper.get_opening_width_mm()
                    )

                    if width is not None:

                        self.get_logger().info(
                            'Gripper target reached and settled. '
                            f'Opening: {width:.3f} mm'
                        )

                    return True

            else:

                stable_since = None

            time.sleep(self.monitor_interval)

        return False

    # ======================================
    # PREPARE GRIPPER
    # ======================================

    def prepare_gripper(self, goal_handle):

        if self.interrupted(goal_handle):
            return False

        if (
            self.gripper.is_open()
            and self.gripper.is_settled()
        ):

            self.get_logger().info(
                'Gripper already open'
            )

            return True

        self.get_logger().info(
            'Opening gripper before pick movement'
        )

        if not self.gripper.open_gripper():
            return False

        return self.wait_for_gripper(
            goal_handle,
            opening=True
        )

    # ======================================
    # STATUS 0: MOVE TO PICK
    # ======================================

    def move_to_pick(
        self,
        goal_handle,
        pick_position
    ):

        if self.interrupted(goal_handle):
            return False

        self.get_logger().info(
            'STATUS 0: Moving to pick pose'
        )

        if not self.arm.move_to_position(pick_position):
            return False

        return self.wait_for_arm(
            goal_handle,
            self.MOVING_TO_PICK
        )

    # ======================================
    # STATUS 1: CLOSE GRIPPER
    # ======================================

    def grip_object(self, goal_handle):

        if self.interrupted(goal_handle):
            return False

        self.get_logger().info(
            'STATUS 1: Closing gripper'
        )

        if not self.gripper.close_gripper():
            return False

        return self.wait_for_gripper(
            goal_handle,
            opening=False,
            status=self.GRIPPING
        )

    # ======================================
    # STATUS 2: MOVE TO DROP
    # ======================================

    def move_to_drop(
        self,
        goal_handle,
        drop_position
    ):

        if self.interrupted(goal_handle):
            return False

        self.get_logger().info(
            'STATUS 2: Moving to drop pose'
        )

        if not self.arm.move_to_position(drop_position):
            return False

        return self.wait_for_arm(
            goal_handle,
            self.MOVING_TO_DROP
        )

    # ======================================
    # STATUS 3: OPEN GRIPPER
    # ======================================

    def release_object(self, goal_handle):

        if self.interrupted(goal_handle):
            return False

        self.get_logger().info(
            'STATUS 3: Opening gripper'
        )

        if not self.gripper.open_gripper():
            return False

        return self.wait_for_gripper(
            goal_handle,
            opening=True,
            status=self.DROPPING
        )

    # ======================================
    # REQUEST ROBOT POSITION HOLD
    # ======================================

    def hold_robot(self):

        if not rclpy.ok():
            return

        try:

            if self.arm.is_ready():
                self.arm.hold_position()

        except Exception as error:

            self.get_logger().error(
                f'Arm hold failed: {error}'
            )

        try:

            if self.gripper.is_ready():
                self.gripper.hold_position()

        except Exception as error:

            self.get_logger().error(
                f'Gripper hold failed: {error}'
            )

    # ======================================
    # HANDLE UNSUCCESSFUL EXECUTION
    # ======================================

    def finish_failure(
        self,
        goal_handle,
        reason,
        hold=False
    ):

        result = PickAndPlace.Result()
        result.success = False

        self.get_logger().error(reason)

        if hold:
            self.hold_robot()

        if goal_handle.is_cancel_requested:

            goal_handle.canceled()

            self.get_logger().warning(
                'Pick-and-place goal canceled'
            )

        elif goal_handle.is_active:

            goal_handle.abort()

            self.get_logger().error(
                'Pick-and-place goal aborted'
            )

        return result

    # ======================================
    # EXECUTE COMPLETE PICK-AND-PLACE
    # ======================================

    def execute_callback(self, goal_handle):

        result = PickAndPlace.Result()
        result.success = False

        motion_started = False

        try:

            self.get_logger().info(
                'Starting pick-and-place execution'
            )

            pick_position = self.extract_position(
                goal_handle.request.pick_pose
            )

            drop_position = self.extract_position(
                goal_handle.request.drop_pose
            )

            if not self.wait_for_robot(goal_handle):

                return self.finish_failure(
                    goal_handle,
                    'Robot is not ready'
                )

            if not self.validate_targets(
                pick_position,
                drop_position
            ):

                return self.finish_failure(
                    goal_handle,
                    'Target validation failed'
                )

            if self.interrupted(goal_handle):

                return self.finish_failure(
                    goal_handle,
                    'Execution interrupted'
                )

            motion_started = True

            if not self.prepare_gripper(goal_handle):

                return self.finish_failure(
                    goal_handle,
                    'Gripper preparation failed',
                    hold=True
                )

            # STATUS 0

            if not self.move_to_pick(
                goal_handle,
                pick_position
            ):

                return self.finish_failure(
                    goal_handle,
                    'Pick movement failed',
                    hold=True
                )

            # STATUS 1

            if not self.grip_object(goal_handle):

                return self.finish_failure(
                    goal_handle,
                    'Gripping phase failed',
                    hold=True
                )

            # STATUS 2

            if not self.move_to_drop(
                goal_handle,
                drop_position
            ):

                return self.finish_failure(
                    goal_handle,
                    'Drop movement failed',
                    hold=True
                )

            # STATUS 3

            if not self.release_object(goal_handle):

                return self.finish_failure(
                    goal_handle,
                    'Release phase failed',
                    hold=True
                )

            # Final interruption check

            if self.interrupted(goal_handle):

                return self.finish_failure(
                    goal_handle,
                    'Execution interrupted',
                    hold=True
                )

            goal_handle.succeed()

            result.success = True

            self.get_logger().info(
                'ALL FOUR PHASES COMPLETED'
            )

            self.get_logger().info(
                'PICK-AND-PLACE SUCCESSFUL'
            )

            return result

        except Exception as error:

            return self.finish_failure(
                goal_handle,
                f'Execution exception: {error}',
                hold=motion_started
            )

        finally:

            with self.goal_lock:
                self.goal_active = False

    # ======================================
    # DESTROY ACTION SERVER
    # ======================================

    def destroy_node(self):

        self.action_server.destroy()

        return super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = PickAndPlaceServer()

    executor = MultiThreadedExecutor(
        num_threads=4
    )

    executor.add_node(node)

    try:

        executor.spin()

    except (
        KeyboardInterrupt,
        ExternalShutdownException
    ):

        pass

    finally:

        node.stop_event.set()

        executor.shutdown()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':

    main()
