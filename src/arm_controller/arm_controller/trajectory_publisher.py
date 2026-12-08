import rclpy

from rclpy.node import Node

from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class TrajectoryPublisher(Node):

    def __init__(self):

        super().__init__('trajectory_publisher')

        # Create the ROS publisher
        self.publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        # Names of the four robotic arm joints
        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        # Predefined joint positions in radians
        self.positions = [

            [0.0, 0.0, 0.0, 0.0],

            [0.5, -0.3, 0.4, 0.2],

            [-0.5, -0.5, 0.2, -0.2],

            [0.0, -0.6, 0.4, 0.3],

            [0.0, 0.0, 0.0, 0.0]

        ]

        self.current_position = 0

        # Publish a new command every 5 seconds
        self.timer = self.create_timer(
            5.0,
            self.publish_trajectory
        )

        self.get_logger().info(
            'Trajectory publisher started.'
        )


    def publish_trajectory(self):

        # Stop after completing all positions
        if self.current_position >= len(self.positions):

            self.timer.cancel()

            self.get_logger().info(
                'All movements completed.'
            )

            return

        # Wait until a subscriber is connected
        if self.publisher.get_subscription_count() == 0:

            self.get_logger().warn(
                'Waiting for trajectory controller...'
            )

            return

        # Create trajectory message
        trajectory = JointTrajectory()

        trajectory.joint_names = self.joint_names

        # Create trajectory point
        point = JointTrajectoryPoint()

        point.positions = self.positions[
            self.current_position
        ]

        # Target movement duration
        point.time_from_start.sec = 3
        point.time_from_start.nanosec = 0

        trajectory.points = [point]

        # Publish the command
        self.publisher.publish(trajectory)

        self.get_logger().info(
            f'Publishing position: {point.positions}'
        )

        self.current_position += 1


def main(args=None):

    rclpy.init(args=args)

    node = TrajectoryPublisher()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
