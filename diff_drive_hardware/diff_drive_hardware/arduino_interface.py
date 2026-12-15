#!/usr/bin/env python3

import time
import math
import serial

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState


class ArduinoInterface(Node):

    def __init__(self):
        super().__init__('arduino_interface')

        # Parameters
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)

        self.serial_port = self.get_parameter(
            'serial_port'
        ).value

        self.baud_rate = self.get_parameter(
            'baud_rate'
        ).value

        # Serial connection
        self.serial = None
        self.connected = False

        self.rx_buffer = ''

        # Wheel velocity commands (rad/s)
        self.left_target = 0.0
        self.right_target = 0.0

        self.last_ros_command_time = None
        self.last_feedback_time = None
        self.last_handshake_time = 0.0
        self.last_connection_attempt = 0.0

        # ROS subscriber
        self.command_sub = self.create_subscription(
            JointState,
            '/robot_wheel_commands',
            self.cmd_callback,
            10
        )

        # ROS publisher
        self.state_pub = self.create_publisher(
            JointState,
            '/robot_wheel_states',
            10
        )

        # Communication loop: 50 Hz
        self.timer = self.create_timer(
            0.02,
            self.communication_loop
        )

        self.get_logger().info('Arduino interface started.')

    # ---------------------------------------------------------
    # ROS command callback
    # ---------------------------------------------------------

    def cmd_callback(self, msg):

        try:
            left_index = msg.name.index('left_wheel_joint')
            right_index = msg.name.index('right_wheel_joint')

            left_velocity = msg.velocity[left_index]
            right_velocity = msg.velocity[right_index]

            if not math.isfinite(left_velocity):
                return

            if not math.isfinite(right_velocity):
                return

            # Clamp wheel velocities to +/- 6 rad/s
            self.left_target = max(
                -6.0, min(6.0, left_velocity)
            )

            self.right_target = max(
                -6.0, min(6.0, right_velocity)
            )

            # self.get_logger().info(f"Received L {self.left_target}, R {self.right_target}")

            self.last_ros_command_time = time.monotonic()

        except (ValueError, IndexError):
            self.get_logger().warning(
                'Invalid wheel command received.'
            )

    # ---------------------------------------------------------
    # Serial connection
    # ---------------------------------------------------------

    def connect_serial(self):

        try:
            self.get_logger().info(
                f'Connecting to Arduino on {self.serial_port}'
            )

            self.serial = serial.Serial(
                self.serial_port,
                self.baud_rate,
                timeout=0,
                write_timeout=0.05
            )

            # Arduino Nano resets when serial connection opens.
            time.sleep(2.0)

            self.serial.reset_input_buffer()
            self.serial.reset_output_buffer()

            self.rx_buffer = ''

            self.connected = False

            self.get_logger().info(
                'Serial connection established. Waiting for handshake.'
            )

        except serial.SerialException as e:

            self.serial = None

            self.get_logger().error(
                f'Serial connection failed: {e}'
            )

    # ---------------------------------------------------------
    # Handshake
    # ---------------------------------------------------------

    def send_handshake(self):

        now = time.monotonic()

        if now - self.last_handshake_time < 0.5:
            return

        try:
            self.serial.write(b'START\n')
            self.last_handshake_time = now

        except serial.SerialException as e:
            self.disconnect_serial(e)

    # ---------------------------------------------------------
    # Send motor commands
    # ---------------------------------------------------------

    def send_command(self):

        now = time.monotonic()

        # Stop if ROS commands become stale.
        if self.last_ros_command_time is None:
            left = 0.0
            right = 0.0

        elif now - self.last_ros_command_time > 0.2:
            left = 0.0
            right = 0.0

        else:
            left = self.left_target
            right = self.right_target

        command = f'CMD,{self.left_target:.4f},{self.right_target:.4f}\n'

        # self.get_logger().info(f"CMD,{self.left_target:.4f},{self.right_target:.4f}\n")

        try:
            self.serial.write(command.encode('utf-8'))

        except serial.SerialException as e:
            self.disconnect_serial(e)

    # ---------------------------------------------------------
    # Receive Arduino messages
    # ---------------------------------------------------------

    def read_serial(self):

        try:

            if self.serial.in_waiting == 0:
                return

            data = self.serial.read(
                self.serial.in_waiting
            ).decode('utf-8', errors='ignore')

            self.rx_buffer += data

            while '\n' in self.rx_buffer:

                line, self.rx_buffer = self.rx_buffer.split(
                    '\n', 1
                )

                line = line.strip()

                if line:
                    self.process_message(line)

        except serial.SerialException as e:
            self.disconnect_serial(e)

    # ---------------------------------------------------------
    # Process Arduino messages
    # ---------------------------------------------------------

    def process_message(self, message):

        # Handshake response
        if message == 'READY':

            if not self.connected:

                self.connected = True
                self.last_feedback_time = time.monotonic()

                self.get_logger().info(
                    'Arduino handshake successful.'
                )

            return

        # Wheel velocity and position feedback
        if message.startswith('STATE,'):

            if not self.connected:
                return

            try:

                parts = message.split(',')

                if len(parts) != 5:
                    return

                left_velocity = float(parts[1])
                right_velocity = float(parts[2])

                self.get_logger().info(
                    f"Left Wheel: {left_velocity:.3f} rad/s | "
                    f"Right Wheel: {right_velocity:.3f} rad/s"
                )

                left_position = float(parts[3])
                right_position = float(parts[4])

                # Validate all feedback values
                if not all(math.isfinite(value) for value in [
                    left_velocity,
                    right_velocity,
                    left_position,
                    right_position
                ]):
                    return

                self.last_feedback_time = time.monotonic()

                # Create JointState message
                msg = JointState()

                msg.header.stamp = self.get_clock().now().to_msg()

                msg.name = [
                    'left_wheel_joint',
                    'right_wheel_joint'
                ]

                msg.position = [
                    left_position,
                    right_position
                ]

                msg.velocity = [
                    left_velocity,
                    right_velocity
                ]

                self.state_pub.publish(msg)

            except (ValueError, IndexError):
                self.get_logger().warning(
                    f'Invalid Arduino feedback: {message}'
                )

    # ---------------------------------------------------------
    # Disconnect and reconnect
    # ---------------------------------------------------------

    def disconnect_serial(self, error=None):

        if error:
            self.get_logger().error(
                f'Serial communication error: {error}'
            )

        if self.serial is not None:

            try:
                self.serial.close()
            except serial.SerialException:
                pass

        self.serial = None
        self.connected = False
        self.rx_buffer = ''

        self.get_logger().warning(
            'Arduino disconnected. Attempting reconnection.'
        )

    # ---------------------------------------------------------
    # Main communication loop
    # ---------------------------------------------------------

    def communication_loop(self):

        now = time.monotonic()

        # Reconnect if serial connection is unavailable.
        if self.serial is None:

            if now - self.last_connection_attempt >= 1.0:

                self.last_connection_attempt = now
                self.connect_serial()

            return

        # Receive incoming messages.
        self.read_serial()

        if self.serial is None:
            return

        # Perform handshake until Arduino responds READY.
        if not self.connected:

            self.send_handshake()
            return

        # Check whether Arduino feedback has stopped.
        if (
            self.last_feedback_time is not None
            and now - self.last_feedback_time > 0.25
        ):

            self.disconnect_serial(
                'Arduino feedback timeout.'
            )

            return

        # Send wheel velocity commands.
        self.send_command()

    # ---------------------------------------------------------
    # Shutdown
    # ---------------------------------------------------------

    def destroy_node(self):

        if self.serial is not None:

            try:
                if self.serial.is_open:
                    self.serial.write(b'CMD,0.0000,0.0000\n')
                    self.serial.flush()
                    self.serial.close()

            except serial.SerialException:
                pass

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = ArduinoInterface()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()