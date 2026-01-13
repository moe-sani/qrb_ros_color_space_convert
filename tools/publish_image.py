#!/usr/bin/env python3
"""Simple republisher that resends /image as /image_rviz with contiguous data buffer.

Run after sourcing your ROS 2 workspace:

source install/setup.bash
python3 tools/republish_image.py

Then in RViz select topic /image_rviz and set transport to 'raw'.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class Republisher(Node):
    def __init__(self):
        super().__init__('image_republisher')
        self.sub = self.create_subscription(
            Image,
            '/image',
            self.cb_image,
            10,
        )
        self.pub = self.create_publisher(Image, '/image_rviz', 10)
        self.get_logger().info('Republisher started: subscribing /image -> publishing /image_rviz')

    def cb_image(self, msg: Image):
        # Ensure data is a contiguous bytes buffer
        try:
            new = Image()
            new.header = msg.header
            new.height = msg.height
            new.width = msg.width
            new.encoding = msg.encoding
            new.is_bigendian = msg.is_bigendian
            new.step = msg.step
            # If msg.data is a list of ints when coming from transports that deserialize oddly,
            # convert to bytes explicitly
            if isinstance(msg.data, (bytes, bytearray)):
                new.data = msg.data
            else:
                # msg.data might be a sequence of ints
                new.data = bytes(msg.data)
            self.pub.publish(new)
            self.get_logger().debug(f'Forwarded image {msg.width}x{msg.height} encoding={msg.encoding}')
        except Exception as e:
            self.get_logger().error(f'Failed to republish image: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = Republisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
