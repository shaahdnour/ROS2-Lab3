import math
import time

import rclpy
import serial

from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory


class SerialBridge(Node):

    def __init__(self):

        super().__init__('serial_bridge')

        # ==================================
        # PARAMETERS
        # ==================================

        self.declare_parameter(
            'port', '/dev/ttyUSB0'
        )

        self.declare_parameter(
            'baud_rate', 115200
        )

        self.declare_parameter(
            'dry_run', True
        )

        self.declare_parameter(
            'servo1_direction', 1
        )

        self.declare_parameter(
            'servo2_direction', 1
        )

        self.declare_parameter(
            'servo1_offset', 90.0
        )

        self.declare_parameter(
            'servo2_offset', 90.0
        )

        self.declare_parameter(
            'min_angle', 0
        )

        self.declare_parameter(
            'max_angle', 180
        )

        self.port = self.get_parameter(
            'port'
        ).value

        self.baud_rate = self.get_parameter(
            'baud_rate'
        ).value

        self.dry_run = self.get_parameter(
            'dry_run'
        ).value

        self.direction1 = self.get_parameter(
            'servo1_direction'
        ).value

        self.direction2 = self.get_parameter(
            'servo2_direction'
        ).value

        self.offset1 = self.get_parameter(
            'servo1_offset'
        ).value

        self.offset2 = self.get_parameter(
            'servo2_offset'
        ).value

        self.min_angle = self.get_parameter(
            'min_angle'
        ).value

        self.max_angle = self.get_parameter(
            'max_angle'
        ).value

        self.serial_connection = None
        self.receive_buffer = bytearray()

        if self.direction1 not in (-1, 1):
            raise ValueError('Invalid servo1 direction')

        if self.direction2 not in (-1, 1):
            raise ValueError('Invalid servo2 direction')

        if not (
            0 <= self.min_angle
            < self.max_angle <= 180
        ):
            raise ValueError('Invalid servo limits')

        # ==================================
        # SERIAL CONNECTION
        # ==================================

        if self.dry_run:

            self.get_logger().info(
                'DRY RUN MODE: No Arduino required'
            )

        else:

            self.connect_serial()

        # ==================================
        # ROS SUBSCRIBER
        # ==================================

        self.subscription = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10
        )

        self.serial_timer = self.create_timer(
            0.05,
            self.read_serial
        )

        self.get_logger().info(
            'Hardware bridge is ready'
        )

        self.get_logger().info(
            'Listening to '
            '/arm_controller/joint_trajectory'
        )

    # ======================================
    # CONNECT TO ARDUINO
    # ======================================

    def connect_serial(self):

        self.get_logger().info(
            f'Opening serial port: {self.port}'
        )

        try:

            self.serial_connection = serial.Serial(
                port=self.port,
                baudrate=self.baud_rate,
                timeout=0.2,
                write_timeout=0.5,
                exclusive=True
            )

            # Nano may reset when serial opens.
            time.sleep(2.5)

            self.serial_connection.reset_input_buffer()

            self.serial_connection.write(
                b'PING\n'
            )

            deadline = time.monotonic() + 3.0

            while time.monotonic() < deadline:

                response = (
                    self.serial_connection.readline()
                    .decode('ascii', errors='replace')
                    .strip()
                )

                if response == 'READY':

                    self.serial_connection.timeout = 0

                    self.get_logger().info(
                        'Arduino connected successfully'
                    )

                    return

            raise RuntimeError(
                'Arduino did not respond with READY'
            )

        except Exception:

            if self.serial_connection is not None:

                self.serial_connection.close()
                self.serial_connection = None

            raise

    # ======================================
    # CONVERT ROS ANGLES TO SERVO ANGLES
    # ======================================

    def convert_angle(
        self,
        radians,
        direction,
        offset
    ):

        degrees = math.degrees(radians)

        raw_angle = offset + direction * degrees

        limited_angle = max(
            self.min_angle,
            min(self.max_angle, raw_angle)
        )

        if limited_angle != raw_angle:

            self.get_logger().warn(
                f'Servo angle clamped: '
                f'{raw_angle:.1f} -> '
                f'{limited_angle:.1f}'
            )

        return int(round(limited_angle))

    # ======================================
    # RECEIVE ROS TRAJECTORY
    # ======================================

    def trajectory_callback(self, msg):

        if len(msg.points) != 1:

            self.get_logger().warn(
                'Only single-point trajectories '
                'are supported by this bridge'
            )

            return

        if (
            'joint1' not in msg.joint_names
            or 'joint2' not in msg.joint_names
        ):

            self.get_logger().warn(
                'Trajectory missing joint1 or joint2'
            )

            return

        point = msg.points[0]

        if len(point.positions) != len(msg.joint_names):

            self.get_logger().warn(
                'Invalid trajectory positions'
            )

            return

        index1 = msg.joint_names.index('joint1')
        index2 = msg.joint_names.index('joint2')

        joint1 = point.positions[index1]
        joint2 = point.positions[index2]

        if not (
            math.isfinite(joint1)
            and math.isfinite(joint2)
        ):

            self.get_logger().warn(
                'Invalid joint angles'
            )

            return

        servo1 = self.convert_angle(
            joint1,
            self.direction1,
            self.offset1
        )

        servo2 = self.convert_angle(
            joint2,
            self.direction2,
            self.offset2
        )

        duration_ms = round(
            point.time_from_start.sec * 1000
            + point.time_from_start.nanosec / 1e6
        )

        duration_ms = max(
            500,
            min(10000, duration_ms)
        )

        command = (
            f'{servo1},{servo2},{duration_ms}\n'
        )

        self.get_logger().info(
            f'ROS joints: '
            f'{math.degrees(joint1):.1f}°, '
            f'{math.degrees(joint2):.1f}°'
        )

        self.send_command(command)

    # ======================================
    # SEND SERIAL COMMAND
    # ======================================

    def send_command(self, command):

        if self.dry_run:

            self.get_logger().info(
                f'[DRY RUN] TX: {command.strip()}'
            )

            return

        if self.serial_connection is None:

            self.get_logger().error(
                'Arduino is not connected'
            )

            return

        try:

            self.serial_connection.write(
                command.encode('ascii')
            )

            self.get_logger().info(
                f'TX: {command.strip()}'
            )

        except serial.SerialException as error:

            self.get_logger().error(
                f'Serial write failed: {error}'
            )

            self.serial_connection.close()
            self.serial_connection = None

    # ======================================
    # RECEIVE ARDUINO RESPONSE
    # ======================================

    def read_serial(self):

        if self.dry_run:
            return

        if self.serial_connection is None:
            return

        try:

            waiting = self.serial_connection.in_waiting

            if waiting > 0:

                data = self.serial_connection.read(
                    min(waiting, 1024)
                )

                self.receive_buffer.extend(data)

                while b'\n' in self.receive_buffer:

                    line, _, remaining = (
                        self.receive_buffer.partition(b'\n')
                    )

                    self.receive_buffer = bytearray(
                        remaining
                    )

                    response = line.decode(
                        'ascii',
                        errors='replace'
                    ).strip()

                    if response:

                        self.get_logger().info(
                            f'Arduino RX: {response}'
                        )

                if len(self.receive_buffer) > 1024:

                    self.receive_buffer.clear()

        except serial.SerialException as error:

            self.get_logger().error(
                f'Serial read failed: {error}'
            )

            self.serial_connection.close()
            self.serial_connection = None

    # ======================================
    # SHUTDOWN
    # ======================================

    def close_serial(self):

        if self.serial_connection is not None:

            try:

                self.serial_connection.write(
                    b'STOP\n'
                )

                self.serial_connection.flush()

            except serial.SerialException:

                pass

            finally:

                self.serial_connection.close()
                self.serial_connection = None


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = SerialBridge()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if node is not None:

            node.close_serial()
            node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
