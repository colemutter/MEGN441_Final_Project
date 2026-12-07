#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
import time
from geometry_msgs.msg import Twist

from rosbot_msgs.action import Motion

VELOCITY = 1.0
W = 5.0

class MotionActionServer(Node):
    def __init__(self):
        super().__init__('motion_action_server')
        ActionServer(self, Motion, 'drive', self.drive)
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)

    def drive(self, goal_handle):
        dist = goal_handle.request.distance
        angle = goal_handle.request.angle
        if dist == 0 and angle != 0:
            t = abs(angle / W)
            w = W
        else:
            t = abs(dist / VELOCITY)
            w = angle / max(0.01, t)
        msg = Twist()

        msg.linear.x = VELOCITY if dist > 0 else -VELOCITY
        msg.angular.z = w

        self.publisher.publish(msg)
        time.sleep(t)
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.publisher.publish(msg)
        goal_handle.succeed()
        return Motion.Result(success=True)

def main():
    rclpy.init()
    rclpy.spin(MotionActionServer())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
