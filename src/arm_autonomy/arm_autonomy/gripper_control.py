import math
import time

import numpy as np

from sensor_msgs.msg import JointState

from trajectory_msgs.msg import (
    JointTrajectory,
    JointTrajectoryPoint
)


class GripperControl:

    def __init__(self, node):

        self.node = node

        # Gripper joint names

        self.joint_names = [
            'gripper_left_joint',
            'gripper_right_joint'
        ]

        # Mechanical limits in metres

        self.minimum_position = 0.0

        self.maximum_position = 0.020

        self.open_positions = np.array([
            0.020,
            0.020
        ])

        self.closed_positions = np.array([
            0.0,
            0.0
        ])

        # Current gripper feedback

        self.current_positions = None

        self.current_velocities = None

        self.last_joint_state_time = None

        # Commanded gripper position

        self.commanded_positions = None

        # Control parameters

        self.position_tolerance = 0.0005

        self.velocity_tolerance = 0.001

        self.feedback_timeout = 2.0

        self.default_duration = 2.0

        self.minimum_gap_mm = 4.0

        # ROS publisher

        self.publisher = node.create_publisher(

            JointTrajectory,

            '/gripper_controller/joint_trajectory',

            10

        )

        # ROS subscriber

        self.subscription = node.create_subscription(

            JointState,

            '/joint_states',

            self.joint_state_callback,

            10

        )

        self.node.get_logger().info(
            'Gripper control module initialized'
        )


    # ======================================
    # RECEIVE GRIPPER JOINT STATES
    # ======================================

    def joint_state_callback(self, msg):

        position_map = dict(
            zip(msg.name, msg.position)
        )

        if not all(
            name in position_map
            for name in self.joint_names
        ):

            return

        positions = np.array([

            position_map[name]

            for name in self.joint_names

        ], dtype=float)

        if not np.all(np.isfinite(positions)):

            return

        velocity_map = dict(
            zip(msg.name, msg.velocity)
        )

        velocities = np.array([

            velocity_map.get(name, np.nan)

            for name in self.joint_names

        ], dtype=float)

        self.current_positions = positions

        self.current_velocities = velocities

        self.last_joint_state_time = (
            time.monotonic()
        )


    # ======================================
    # CHECK FEEDBACK FRESHNESS
    # ======================================

    def feedback_is_fresh(self):

        if self.last_joint_state_time is None:

            return False

        age = (
            time.monotonic()
            - self.last_joint_state_time
        )

        return age <= self.feedback_timeout


    # ======================================
    # CHECK CONTROLLER CONNECTION
    # ======================================

    def controller_available(self):

        return (
            self.publisher.get_subscription_count()
            > 0
        )


    # ======================================
    # CHECK GRIPPER READINESS
    # ======================================

    def is_ready(self):

        return (

            self.current_positions is not None

            and self.feedback_is_fresh()

            and self.controller_available()

        )


    # ======================================
    # GET CURRENT FINGER POSITIONS
    # ======================================

    def get_current_positions(self):

        if not self.feedback_is_fresh():

            return None

        if self.current_positions is None:

            return None

        return self.current_positions.copy()


    # ======================================
    # VALIDATE GRIPPER POSITIONS
    # ======================================

    def positions_are_valid(self, positions):

        q = np.asarray(
            positions,
            dtype=float
        )

        if q.shape != (2,):

            return False

        if not np.all(np.isfinite(q)):

            return False

        return bool(

            np.all(q >= self.minimum_position)

            and

            np.all(q <= self.maximum_position)

        )


    # ======================================
    # PUBLISH GRIPPER TRAJECTORY
    # ======================================

    def publish_trajectory(
        self,
        positions,
        duration=None
    ):

        if duration is None:

            duration = self.default_duration

        q = np.asarray(
            positions,
            dtype=float
        )

        if not self.positions_are_valid(q):

            self.node.get_logger().error(
                'Invalid gripper joint positions'
            )

            return False

        if (

            not math.isfinite(duration)

            or duration <= 0

        ):

            self.node.get_logger().error(
                'Invalid gripper trajectory duration'
            )

            return False

        if not self.is_ready():

            self.node.get_logger().error(
                'Gripper is not ready'
            )

            return False

        trajectory = JointTrajectory()

        trajectory.joint_names = (
            self.joint_names.copy()
        )

        point = JointTrajectoryPoint()

        point.positions = q.tolist()

        total_nanoseconds = round(
            duration * 1_000_000_000
        )

        seconds, nanoseconds = divmod(

            total_nanoseconds,

            1_000_000_000

        )

        point.time_from_start.sec = int(
            seconds
        )

        point.time_from_start.nanosec = int(
            nanoseconds
        )

        trajectory.points = [point]

        self.publisher.publish(trajectory)

        self.commanded_positions = q.copy()

        self.node.get_logger().info(
            'Gripper trajectory published'
        )

        return True


    # ======================================
    # OPEN GRIPPER
    # ======================================

    def open_gripper(self, duration=None):

        return self.publish_trajectory(

            self.open_positions,

            duration

        )


    # ======================================
    # CLOSE GRIPPER
    # ======================================

    def close_gripper(self, duration=None):

        return self.publish_trajectory(

            self.closed_positions,

            duration

        )


    # ======================================
    # SET OPENING PERCENTAGE
    # ======================================

    def set_opening(
        self,
        percentage,
        duration=None
    ):

        if (

            not math.isfinite(percentage)

            or percentage < 0.0

            or percentage > 100.0

        ):

            self.node.get_logger().error(
                'Opening must be between 0 and 100'
            )

            return False

        fraction = percentage / 100.0

        position = (

            self.minimum_position

            + fraction * (

                self.maximum_position

                - self.minimum_position

            )

        )

        return self.publish_trajectory(

            [position, position],

            duration

        )


    # ======================================
    # GET CURRENT GRIPPER WIDTH
    # ======================================

    def get_opening_width_mm(self):

        positions = self.get_current_positions()

        if positions is None:

            return None

        opening = (

            self.minimum_gap_mm

            + np.sum(positions) * 1000.0

        )

        return float(opening)


    # ======================================
    # CALCULATE POSITION ERROR
    # ======================================

    def position_error_mm(self):

        current = self.get_current_positions()

        if (

            current is None

            or self.commanded_positions is None

        ):

            return None

        error = np.max(

            np.abs(

                self.commanded_positions

                - current

            )

        )

        return float(error * 1000.0)


    # ======================================
    # CHECK TARGET ARRIVAL
    # ======================================

    def has_arrived(self):

        error = self.position_error_mm()

        if error is None:

            return False

        return (

            error

            <= self.position_tolerance * 1000.0

        )


    # ======================================
    # CHECK WHETHER GRIPPER IS SETTLED
    # ======================================

    def is_settled(self):

        if not self.feedback_is_fresh():

            return False

        if self.current_velocities is None:

            return False

        if not np.all(

            np.isfinite(self.current_velocities)

        ):

            return False

        return bool(

            np.max(

                np.abs(self.current_velocities)

            )

            <= self.velocity_tolerance

        )


    # ======================================
    # CHECK FULLY OPEN CONDITION
    # ======================================

    def is_open(self):

        current = self.get_current_positions()

        if current is None:

            return False

        return bool(

            np.all(

                np.abs(

                    current - self.open_positions

                )

                <= self.position_tolerance

            )

        )


    # ======================================
    # CHECK FULLY CLOSED CONDITION
    # ======================================

    def is_closed(self):

        current = self.get_current_positions()

        if current is None:

            return False

        return bool(

            np.all(

                np.abs(

                    current - self.closed_positions

                )

                <= self.position_tolerance

            )

        )


    # ======================================
    # REQUEST POSITION HOLD
    # ======================================

    def hold_position(self):

        current = self.get_current_positions()

        if current is None:

            self.node.get_logger().error(
                'Cannot hold: gripper feedback unavailable'
            )

            return False

        current = np.clip(

            current,

            self.minimum_position,

            self.maximum_position

        )

        return self.publish_trajectory(

            current,

            duration=0.5

        )

