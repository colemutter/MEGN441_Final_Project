import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist


class TeleopJoy(Node):
    def __init__(self):
        super().__init__('teleop_joy')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscription = self.create_subscription(Joy, '/ros_robot_controller/joy', self.joy_callback, 10)

    def joy_callback(self, msg):
        twist = Twist()
        twist.linear.x = msg.axes[1] * 0.2   #Left Stick
        twist.angular.z = msg.axes[2] * 0.5  #Right Stick
        self.publisher.publish(twist)


def main():
    rclpy.init()
    node = TeleopJoy()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

