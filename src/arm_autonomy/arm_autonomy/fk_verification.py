import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import JointState

from tf2_ros import Buffer
from tf2_ros import TransformListener
from tf2_ros import TransformException

from arm_autonomy.forward_kinematics import get_position


class FKVerification(Node):

    def __init__(self):

        super().__init__('fk_verification')

        self.arm_joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        self.latest_joint_state = None

        self.tolerance_mm = 1.0

        # TF buffer and listener

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Subscribe to robot joint states

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        # Verify FK once every second

        self.timer = self.create_timer(
            1.0,
            self.verify_fk
        )

        self.get_logger().info(
            'FK verification node started'
        )

    def joint_state_callback(self, msg):

        self.latest_joint_state = msg

    def verify_fk(self):

        if self.latest_joint_state is None:

            self.get_logger().info(
                'Waiting for joint states...'
            )

            return

        msg = self.latest_joint_state

        # Match joint names with their positions

        joint_map = dict(
            zip(msg.name, msg.position)
        )

        if not all(
            name in joint_map
            for name in self.arm_joint_names
        ):

            self.get_logger().warning(
                'Required arm joints are missing'
            )

            return

        joint_angles = [
            joint_map[name]
            for name in self.arm_joint_names
        ]

        # Calculate position using our FK

        fk_position = get_position(joint_angles)

        # Read TF at the joint state timestamp

        try:

            transform = self.tf_buffer.lookup_transform(
                'base_link',
                'tcp_link',
                Time.from_msg(msg.header.stamp)
            )

        except TransformException:

            self.get_logger().info(
                'Waiting for matching TF transform...'
            )

            return

        tf_position = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z
        ])

        # Calculate position difference

        error_mm = (
            np.linalg.norm(
                fk_position - tf_position
            ) * 1000.0
        )

        joint_angles_deg = np.degrees(
            joint_angles
        )

        if error_mm <= self.tolerance_mm:

            status = 'PASS'

        else:

            status = 'FAIL'

        print('\n' + '=' * 50)

        print('FK VERIFICATION')

        print(
            'Joint angles (deg):',
            np.round(joint_angles_deg, 3)
        )

        print(
            'Calculated FK (mm):',
            np.round(fk_position * 1000, 3)
        )

        print(
            'ROS TF position (mm):',
            np.round(tf_position * 1000, 3)
        )

        print(
            f'Position error: {error_mm:.6f} mm'
        )

        print(
            f'Verification: {status}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = FKVerification()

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

