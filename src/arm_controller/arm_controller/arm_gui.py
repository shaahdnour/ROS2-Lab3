import math
import tkinter as tk

import rclpy

from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState


class ArmGUI(Node):

    def __init__(self):

        super().__init__('arm_gui')

        # ROS publisher
        self.publisher = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )

        # ROS subscriber
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4'
        ]

        self.joint_labels = [
            'Joint 1 - Base',
            'Joint 2 - Shoulder',
            'Joint 3 - Elbow',
            'Joint 4 - End Effector'
        ]

        self.actual_positions = {}

        self.sliders = []
        self.actual_labels = []

        self.demo_running = False
        self.demo_index = 0
        self.demo_job = None

        self.demo_positions = [
            [0, 0, 0, 0],
            [30, -20, 20, 10],
            [-30, -30, 10, -10],
            [0, -35, 20, 15],
            [0, 0, 0, 0]
        ]

        # GUI colors
        self.background = '#101820'
        self.panel = '#1B2836'
        self.blue = '#2878D0'
        self.white = '#F0F4F8'
        self.green = '#45D483'

        # Create main window
        self.root = tk.Tk()

        self.root.title(
            'ROS 2 Robotic Arm Control'
        )

        self.root.geometry('760x650')

        self.root.configure(
            bg=self.background
        )

        self.root.protocol(
            'WM_DELETE_WINDOW',
            self.close_gui
        )

        self.create_interface()

        # Process ROS callbacks without freezing GUI
        self.root.after(
            30,
            self.process_ros
        )


    def create_interface(self):

        # Main title
        tk.Label(
            self.root,
            text='ROBOTIC ARM CONTROL',
            font=('Arial', 22, 'bold'),
            bg=self.background,
            fg=self.white
        ).pack(pady=(20, 5))

        tk.Label(
            self.root,
            text='ROS 2 JAZZY | FOUR JOINT SYSTEM',
            font=('Arial', 11),
            bg=self.background,
            fg='#90A4B8'
        ).pack()

        # Connection status
        self.connection_label = tk.Label(
            self.root,
            text='Waiting for trajectory subscriber...',
            bg=self.background,
            fg='#FFB74D',
            font=('Arial', 11)
        )

        self.connection_label.pack(pady=15)

        # Joint control panel
        joint_panel = tk.Frame(
            self.root,
            bg=self.panel,
            padx=20,
            pady=15
        )

        joint_panel.pack(
            fill='x',
            padx=25
        )

        tk.Label(
            joint_panel,
            text='JOINT',
            bg=self.panel,
            fg=self.white
        ).grid(row=0, column=0)

        tk.Label(
            joint_panel,
            text='TARGET ANGLE',
            bg=self.panel,
            fg=self.white
        ).grid(row=0, column=1)

        tk.Label(
            joint_panel,
            text='ACTUAL ANGLE',
            bg=self.panel,
            fg=self.white
        ).grid(row=0, column=2)

        for i in range(4):

            tk.Label(
                joint_panel,
                text=self.joint_labels[i],
                font=('Arial', 11),
                bg=self.panel,
                fg=self.white
            ).grid(
                row=i + 1,
                column=0,
                sticky='w',
                pady=10
            )

            slider = tk.Scale(
                joint_panel,
                from_=-90,
                to=90,
                resolution=1,
                orient='horizontal',
                length=280,
                bg=self.panel,
                fg=self.white,
                troughcolor='#34495E',
                highlightthickness=0
            )

            slider.set(0)

            slider.grid(
                row=i + 1,
                column=1,
                padx=15
            )

            self.sliders.append(slider)

            actual = tk.Label(
                joint_panel,
                text='--',
                width=10,
                font=('Arial', 12, 'bold'),
                bg=self.panel,
                fg=self.green
            )

            actual.grid(
                row=i + 1,
                column=2
            )

            self.actual_labels.append(actual)

        # Movement duration
        duration_frame = tk.Frame(
            self.root,
            bg=self.background
        )

        duration_frame.pack(pady=20)

        tk.Label(
            duration_frame,
            text='Movement duration (seconds):',
            bg=self.background,
            fg=self.white,
            font=('Arial', 11)
        ).pack(side='left')

        self.duration = tk.Spinbox(
            duration_frame,
            from_=0.5,
            to=10.0,
            increment=0.5,
            width=6,
            font=('Arial', 12)
        )

        self.duration.delete(0, 'end')
        self.duration.insert(0, '0.5')

        self.duration.pack(
            side='left',
            padx=10
        )

        # Control buttons
        buttons = tk.Frame(
            self.root,
            bg=self.background
        )

        buttons.pack(pady=5)

        self.create_button(
            buttons,
            'SEND POSITION',
            self.send_position,
            0, 0
        )

        self.create_button(
            buttons,
            'HOME POSITION',
            self.home_position,
            0, 1
        )

        self.create_button(
            buttons,
            'DEMONSTRATION',
            self.start_demo,
            1, 0
        )

        self.create_button(
            buttons,
            'STOP DEMO',
            self.stop_demo,
            1, 1
        )

        # Status display
        self.status_label = tk.Label(
            self.root,
            text='Status: Ready',
            font=('Arial', 11),
            bg=self.background,
            fg=self.green,
            wraplength=700
        )

        self.status_label.pack(pady=20)


    def create_button(
        self,
        parent,
        text,
        command,
        row,
        column
    ):

        tk.Button(
            parent,
            text=text,
            command=command,
            width=22,
            height=2,
            font=('Arial', 11, 'bold'),
            bg=self.blue,
            fg='white',
            activebackground='#1D5DA3',
            activeforeground='white',
            relief='flat'
        ).grid(
            row=row,
            column=column,
            padx=8,
            pady=6
        )


    def joint_state_callback(self, msg):

        for name, position in zip(
            msg.name,
            msg.position
        ):

            self.actual_positions[name] = (
                math.degrees(position)
            )


    def process_ros(self):

        if not rclpy.ok():
            self.root.destroy()
            return

        rclpy.spin_once(
            self,
            timeout_sec=0.0
        )

        # Update actual joint feedback
        for i, name in enumerate(
            self.joint_names
        ):

            if name in self.actual_positions:

                angle = self.actual_positions[name]

                self.actual_labels[i].configure(
                    text=f'{angle:.1f}°'
                )

        # Update connection status
        if self.publisher.get_subscription_count() > 0:

            self.connection_label.configure(
                text='● Trajectory subscriber detected',
                fg=self.green
            )

        else:

            self.connection_label.configure(
                text='● No trajectory subscriber',
                fg='#FFB74D'
            )

        self.root.after(
            30,
            self.process_ros
        )


    def publish_angles(self, angles):

        if self.publisher.get_subscription_count() == 0:

            self.status_label.configure(
                text='Status: No trajectory subscriber'
            )

            return False

        try:

            duration = float(
                self.duration.get()
            )

            if not math.isfinite(duration):
                raise ValueError

            if not 0.5 <= duration <= 10.0:
                raise ValueError

        except ValueError:

            self.status_label.configure(
                text='Status: Enter duration from 0.5 to 10 seconds'
            )

            return False

        # Convert degrees to radians
        positions = [
            math.radians(angle)
            for angle in angles
        ]

        # Create trajectory
        trajectory = JointTrajectory()

        trajectory.joint_names = (
            self.joint_names
        )

        point = JointTrajectoryPoint()

        point.positions = positions

        total_ns = round(
            duration * 1_000_000_000
        )

        point.time_from_start.sec = (
            total_ns // 1_000_000_000
        )

        point.time_from_start.nanosec = (
            total_ns % 1_000_000_000
        )

        trajectory.points = [point]

        self.publisher.publish(trajectory)

        self.status_label.configure(
            text=f'Status: Command sent {angles} degrees'
        )

        self.get_logger().info(
            f'Published joint angles: {positions}'
        )

        return True


    def send_position(self):

        self.stop_demo()

        angles = [
            slider.get()
            for slider in self.sliders
        ]

        self.publish_angles(angles)


    def home_position(self):

        self.stop_demo()

        for slider in self.sliders:

            slider.set(0)

        self.publish_angles(
            [0, 0, 0, 0]
        )


    def start_demo(self):

        self.stop_demo()

        self.demo_running = True

        self.demo_index = 0

        self.run_demo_step()


    def run_demo_step(self):

        self.demo_job = None

        if not self.demo_running:

            return

        if self.demo_index >= len(
            self.demo_positions
        ):

            self.demo_running = False

            self.status_label.configure(
                text='Status: All demonstration commands sent'
            )

            return

        angles = self.demo_positions[
            self.demo_index
        ]

        for slider, angle in zip(
            self.sliders,
            angles
        ):

            slider.set(angle)

        if not self.publish_angles(angles):

            self.demo_running = False

            return

        self.demo_index += 1

        duration = float(
            self.duration.get()
        )

        delay = int(
            (duration + 2.0) * 1000
        )

        self.demo_job = self.root.after(
            delay,
            self.run_demo_step
        )


    def stop_demo(self):

        self.demo_running = False

        if self.demo_job is not None:

            self.root.after_cancel(
                self.demo_job
            )

            self.demo_job = None

        self.status_label.configure(
            text='Status: Demonstration stopped'
        )


    def close_gui(self):

        self.stop_demo()

        self.root.destroy()


def main(args=None):

    rclpy.init(args=args)

    node = ArmGUI()

    try:

        node.root.mainloop()

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
