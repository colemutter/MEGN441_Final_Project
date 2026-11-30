#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from ros_robot_controller.ros_robot_controller_sdk import Board

from rosbot_msgs.action import Gripper, MoveArm
from rosbot_msgs.srv import IK


GRIPPER_OPEN = 100
GRIPPER_CLOSED = 600

MOVE_TIME = 5.0
GRIP_TIME = 3.0


class ArmActionServer(Node):
    def __init__(self):
        super().__init__('arm_action_server')
        self.board = Board()
        self.ik_client = self.create_client(IK, 'ik_service')

        ActionServer(self, Gripper, 'open_gripper', self.open_gripper)
        ActionServer(self, Gripper, 'close_gripper', self.close_gripper)
        ActionServer(self, MoveArm, 'move_arm', self.move_arm)
        ActionServer(self, Gripper, 'reset_arm', self.reset_arm)

    def move_servos(self, targets, duration):
        self.board.bus_servo_set_position(duration, targets)
        time.sleep(duration)

    def open_gripper(self, goal_handle):
        self.move_servos([(10, GRIPPER_OPEN)], GRIP_TIME)
        goal_handle.succeed()
        return Gripper.Result(success=True)

    def close_gripper(self, goal_handle):
        self.move_servos([(10, GRIPPER_CLOSED)], GRIP_TIME)
        goal_handle.succeed()
        return Gripper.Result(success=True)

    def reset_arm(self, goal_handle):
        self.move_servos([(1, 500), (2, 750), (3, 40), (4, 250), (5, 500)], MOVE_TIME)
        goal_handle.succeed()
        return Gripper.Result(success=True)

    async def move_arm(self, goal_handle):
        req = IK.Request()
        req.position.x = goal_handle.request.x
        req.position.y = goal_handle.request.y
        req.position.z = goal_handle.request.z
        self.ik_client.wait_for_service()
        res = await self.ik_client.call_async(req)

        if not res.success:
            goal_handle.abort()
            return MoveArm.Result(success=False)

        p = res.position
        self.move_servos([(1, p.pos1), (2, p.pos2), (3, p.pos3), (4, p.pos4), (5, p.pos5)], MOVE_TIME)
        goal_handle.succeed()
        return MoveArm.Result(success=True)


def main():
    rclpy.init()
    rclpy.spin(ArmActionServer())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
