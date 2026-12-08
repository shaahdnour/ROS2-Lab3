import math
import time

import numpy as np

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


class ArmMotion:

    def __init__(self, node):

        self.node = node

        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        self.current_angles = None

        self.current_velocities = None

        self.last_joint_state_time = None

        self.commanded_angles = None

        self.target_position = None

        self.position_tolerance_mm = 2.0

        self.joint_tolerance_deg = 0.5

        self.feedback_timeout = 2.0

        self.max_joint_speed = 0.5

        self.publisher = node.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        self.subscription = node.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.node.get_logger().info(
            'Arm motion module initialized'
        )


    # ======================================
    # RECEIVE CURRENT JOINT STATES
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

        angles = np.array([
            position_map[name]
            for name in self.joint_names
        ], dtype=float)

        if not np.all(np.isfinite(angles)):
            return

        velocity_map = dict(
            zip(msg.name, msg.velocity)
        )

        velocities = np.array([
            velocity_map.get(name, np.nan)
            for name in self.joint_names
        ], dtype=float)

        self.current_angles = angles

        self.current_velocities = velocities

        self.last_joint_state_time = (
            time.monotonic()
        )


    # ======================================
    # CHECK JOINT FEEDBACK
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
    # CHECK CONTROLLER AVAILABILITY
    # ======================================

    def controller_available(self):

        return (
            self.publisher.get_subscription_count()
            > 0
        )


    # ======================================
    # CHECK ROBOT READINESS
    # ======================================

    def is_ready(self):

        return (
            self.current_angles is not None
            and self.feedback_is_fresh()
            and self.controller_available()
        )


    # ======================================
    # GET CURRENT JOINT ANGLES
    # ======================================

    def get_current_angles(self):

        if not self.feedback_is_fresh():
            return None

        if self.current_angles is None:
            return None

        return self.current_angles.copy()


    # ======================================
    # GET CURRENT TCP POSITION
    # ======================================

    def get_current_position(self):

        angles = self.get_current_angles()

        if angles is None:
            return None

        return get_position(angles)


    # ======================================
    # CALCULATE DISTANCE TO TARGET
    # ======================================

    def distance_to_target_mm(
        self,
        target_position=None
    ):

        if target_position is None:

            target_position = (
                self.target_position
            )

        if target_position is None:
            return None

        current_position = (
            self.get_current_position()
        )

        if current_position is None:
            return None

        target = np.asarray(
            target_position,
            dtype=float
        )

        if (
            target.shape != (3,)
            or not np.all(np.isfinite(target))
        ):
            return None

        distance = np.linalg.norm(
            target - current_position
        )

        return float(distance * 1000.0)


    # ======================================
    # CALCULATE IK SOLUTION
    # ======================================

    def solve_target(
        self,
        target_position,
        current_angles=None
    ):

        target = np.asarray(
            target_position,
            dtype=float
        )

        if (
            target.shape != (3,)
            or not np.all(np.isfinite(target))
        ):

            self.node.get_logger().error(
                'Invalid target coordinates'
            )

            return None

        if current_angles is None:

            current_angles = (
                self.get_current_angles()
            )

        if current_angles is None:

            self.node.get_logger().error(
                'Current joint angles unavailable'
            )

            return None

        solution = inverse_kinematics(
            target,
            current_angles
        )

        if solution is None:

            self.node.get_logger().error(
                'No valid IK solution found'
            )

            return None

        if not within_joint_limits(solution):

            self.node.get_logger().error(
                'IK solution violates joint limits'
            )

            return None

        return solution


    # ======================================
    # CALCULATE TRAJECTORY DURATION
    # ======================================

    def calculate_duration(
        self,
        target_angles,
        minimum_duration=3.0
    ):

        current = self.get_current_angles()

        if current is None:
            return None

        target = np.asarray(
            target_angles,
            dtype=float
        )

        if not within_joint_limits(target):
            return None

        maximum_displacement = float(
            np.max(
                np.abs(target - current)
            )
        )

        required_duration = (
            maximum_displacement
            / self.max_joint_speed
        )

        return max(
            minimum_duration,
            required_duration
        )


    # ======================================
    # PUBLISH JOINT TRAJECTORY
    # ======================================

    def publish_joint_trajectory(
        self,
        joint_angles,
        duration=5.0
    ):

        q = np.asarray(
            joint_angles,
            dtype=float
        )

        if not within_joint_limits(q):

            self.node.get_logger().error(
                'Invalid joint trajectory'
            )

            return False

        if (
            not math.isfinite(duration)
            or duration <= 0
        ):

            self.node.get_logger().error(
                'Invalid trajectory duration'
            )

            return False

        if not self.is_ready():

            self.node.get_logger().error(
                'Robot is not ready'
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

        self.commanded_angles = q.copy()

        self.target_position = get_position(q)

        self.node.get_logger().info(
            'Arm trajectory published'
        )

        return True


    # ======================================
    # MOVE TO CARTESIAN TARGET
    # ======================================

    def move_to_position(
        self,
        target_position,
        duration=None
    ):

        if not self.is_ready():

            self.node.get_logger().error(
                'Robot is not ready'
            )

            return False

        target = np.asarray(
            target_position,
            dtype=float
        )

        q = self.solve_target(target)

        if q is None:
            return False

        if duration is None:

            duration = (
                self.calculate_duration(q)
            )

        if duration is None:
            return False

        success = self.publish_joint_trajectory(
            q,
            duration
        )

        if success:

            self.target_position = (
                target.copy()
            )

        return success


    # ======================================
    # GET JOINT POSITION ERROR
    # ======================================

    def joint_error_deg(self):

        current = self.get_current_angles()

        if (
            current is None
            or self.commanded_angles is None
        ):
            return None

        error = np.abs(
            np.degrees(
                self.commanded_angles - current
            )
        )

        return float(np.max(error))


    # ======================================
    # CHECK TARGET ARRIVAL
    # ======================================

    def has_arrived(self):

        distance = (
            self.distance_to_target_mm()
        )

        joint_error = (
            self.joint_error_deg()
        )

        if (
            distance is None
            or joint_error is None
        ):
            return False

        return (
            distance <= self.position_tolerance_mm
            and
            joint_error <= self.joint_tolerance_deg
        )


    # ======================================
    # CHECK WHETHER ARM IS SETTLED
    # ======================================

    def is_settled(
        self,
        velocity_tolerance=0.02
    ):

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
            ) <= velocity_tolerance
        )


    # ======================================
    # RETURN TO HOME
    # ======================================

    def move_home(self, duration=5.0):

        return self.publish_joint_trajectory(
            [0.0, 0.0, 0.0, 0.0],
            duration
        )


    # ======================================
    # REQUEST POSITION HOLD
    # ======================================

    def hold_position(self):

        current = self.get_current_angles()

        if current is None:

            self.node.get_logger().error(
                'Cannot hold position: '
                'joint feedback unavailable'
            )

            return False

        return self.publish_joint_trajectory(
            current,
            duration=0.5
        )

