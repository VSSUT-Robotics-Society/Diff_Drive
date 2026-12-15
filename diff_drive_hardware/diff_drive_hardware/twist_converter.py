import rclpy

from rclpy.node import Node

from geometry_msgs.msg import Twist, TwistStamped


class TwistConverter(Node):

    def __init__(self):
        super().__init__('twist_converter')

        # Subscribe to the unstamped Twist from teleop
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Publish stamped velocity commands for diff_drive_controller
        self.publisher = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        self.get_logger().info(
            'Twist converter started: Twist -> TwistStamped'
        )

    def cmd_vel_callback(self, msg):

        stamped_msg = TwistStamped()

        # Use current ROS time
        stamped_msg.header.stamp = self.get_clock().now().to_msg()

        # Copy velocity commands
        stamped_msg.twist = msg

        self.publisher.publish(stamped_msg)


def main(args=None):

    rclpy.init(args=args)

    node = TwistConverter()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()