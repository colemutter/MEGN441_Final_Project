#!/usr/bin/env python3

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from ros_robot_controller.ros_robot_controller_sdk import Board

from geometry_msgs.msg import Point
from rosbot_msgs.action import Gripper, MoveArm, LookForBlocks
from rosbot_msgs.msg import ArmPosition, BlockDetection
from rosbot_msgs.srv import IK, FK, ArmPose


GRIPPER_OPEN = 100
GRIPPER_CLOSED = 600

MOVE_TIME = 5.0
GRIP_TIME = 3.0

# Where look_for_blocks puts the gripper (base_link x, y, z; gripper points straight down)
LOOK_POSES = [(0.0, 0.18, 0.18),   # left
              (0.18, 0.0, 0.18),   # front
              (0.0, -0.18, 0.18)]  # right
LOOK_TIME = 1.0  # seconds to collect detections at each pose

# Camera optical frame (x right, y down, z out of the lens) in the FK tool frame.
# From the JetRover URDF (camera is fixed to link4); assumes joint 5 is at 500.
TOOL_T_CAM = np.array([[0, 0, 1, -0.107],
                       [-1, 0, 0, 0],
                       [0, -1, 0, 0.0507],
                       [0, 0, 0, 1]])


class ArmActionServer(Node):
    def __init__(self):
        super().__init__('arm_action_server')
        self.board = Board()
        self.board.enable_reception()  # needed to read servo positions back
        self.ik_client = self.create_client(IK, 'ik_service')
        # Own callback group so get_arm_pose (a service callback) can await the FK reply
        self.fk_client = self.create_client(FK, 'fk_service', callback_group=ReentrantCallbackGroup())

        self.create_service(ArmPose, 'get_arm_pose', self.get_arm_pose)

        self.detections = {}  # latest block position (camera frame) per color
        self.create_subscription(BlockDetection, '/block_detector/block_detections',
                                 self.on_block, 10)
        ActionServer(self, LookForBlocks, 'look_for_blocks', self.look_for_blocks)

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

    async def get_arm_pose(self, request, response):
        # Read the current pulses from the board, then ask ik_node for the FK
        pulses = []
        for servo_id in [1, 2, 3, 4, 5]:
            p = self.board.bus_servo_read_position(servo_id)
            if p is None:
                self.get_logger().warn(f'Could not read servo {servo_id}')
                response.success = False
                return response
            pulses.append(p[0])

        req = FK.Request()
        req.position = ArmPosition(pos1=pulses[0], pos2=pulses[1], pos3=pulses[2],
                                   pos4=pulses[3], pos5=pulses[4])
        self.fk_client.wait_for_service()
        res = await self.fk_client.call_async(req)

        response.success = res.success
        response.pose = res.pose
        response.transform = res.transform
        return response

    async def move_to(self, x, y, z):
        # IK -> servos. Returns False if the target is out of reach.
        req = IK.Request()
        req.position.x, req.position.y, req.position.z = float(x), float(y), float(z)
        self.ik_client.wait_for_service()
        res = await self.ik_client.call_async(req)
        if not res.success:
            return False

        p = res.position
        self.move_servos([(1, p.pos1), (2, p.pos2), (3, p.pos3), (4, p.pos4), (5, p.pos5)], MOVE_TIME)
        return True

    async def move_arm(self, goal_handle):
        g = goal_handle.request
        if not await self.move_to(g.x, g.y, g.z):
            goal_handle.abort()
            return MoveArm.Result(success=False)
        goal_handle.succeed()
        return MoveArm.Result(success=True)

    def on_block(self, msg):
        self.detections[msg.color] = msg.position

    async def look_for_blocks(self, goal_handle):
        result = LookForBlocks.Result(success=True)
        for x, y, z in LOOK_POSES:
            if not await self.move_to(x, y, z):
                continue

            # Collect fresh detections now that the arm is still
            self.detections = {}
            time.sleep(LOOK_TIME)
            seen = dict(self.detections)

            pose = await self.get_arm_pose(ArmPose.Request(), ArmPose.Response())
            if not pose.success:
                continue

            # camera frame -> base_link
            T = np.array(pose.transform).reshape(4, 4) @ TOOL_T_CAM
            for color, p in seen.items():
                bx, by, bz = (T @ [p.x, p.y, p.z, 1.0])[:3]
                self.get_logger().info(f'{color} block at ({bx:.3f}, {by:.3f}, {bz:.3f})')
                result.colors.append(color)
                result.positions.append(Point(x=float(bx), y=float(by), z=float(bz)))

        goal_handle.succeed()
        return result


def main():
    rclpy.init()
    # Multi-threaded so block detections keep arriving while an action is sleeping
    executor = MultiThreadedExecutor()
    executor.add_node(ArmActionServer())
    executor.spin()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
