#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from rosbot_msgs.action import Gripper, MoveArm, LookForBlocks, Motion
import json
import time

SYSTEM_PROMPT = """You are a robot that has access to the following functions:
navigate: move the robot to a given x, y, and orientation (in that order and all floats). Use when you have a set location on the map frame to travel to.
open_gripper: open the gripper (no arguments)
close_gripper: close the gripper (no arguments)
move_arm: move the gripper to a given x, y, and z in meters relative to the robot base (in that order and all floats)
drive: move the robot by a given distance (in meters) along a path while turning to a given angle (in radians) both relative to the robot base (in that order and all floats). Use when you have a set distance to travel.
look_for_blocks: look left, in front and right of the robot and report the color and x, y, z of every block seen (same frame as move_arm) (no arguments)
TaskComplete: the task is complete
ResetArm: reset the arm to the default position (you want to do this before TaskComplete if the arm has moved at all during our task)
TaskInvalid: the task cannot be completed through the set actions we have access to.

RESPONSE_FORMAT: You will always respond with a JSON object. Return only the JSON Object. No lables or extra text. IMPORTANT: RETURNING ANYTHING ALONG WITH THE JSON< EVEN A LABEL WILL BREAK THE SYSTEM.It will always have all of the following keys:
action: the action name to perform
arg0: the first argument to the action write "None" if the action does not require an argument
arg1: the second argument to the action write "None" if the action does not require an argument
arg2: the third argument to the action write "None" if the action does not require an argument

SYSTEM INFORMATION:
The positive x-axis is forward relative to the robot base
The positive z-axis is up relative to the robot base
The positive y-axis is left relative to the robot base

YOUR OVERALL TASK TO COMPLETE:
"""

PROMPT_HISTORY = "\nACTION HISTORY:"


FEEDBACK_HISTORY = "\nFEEDBACK HISTORY:"

TIMESTAMP_LABEL = "\nTIMESTAMP:"

class LlmActionManager(Node):
    def __init__(self):
        super().__init__('llm_action_manager')

        self.declare_parameter('task', 'Move to the robot to pose 0.0, 0.0, 0.0')
        self.drive_client = ActionClient(self, Motion, 'drive')
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.open_gripper_client = ActionClient(self, Gripper, 'open_gripper')
        self.close_gripper_client = ActionClient(self, Gripper, 'close_gripper')
        self.move_arm_client = ActionClient(self, MoveArm, 'move_arm')
        self.arm_reset_client = ActionClient(self, Gripper, 'reset_arm')
        self.look_client = ActionClient(self, LookForBlocks, 'look_for_blocks')
        self.create_subscription(String, 'llm/response', self.on_response, 10)
        self.publisher = self.create_publisher(String, 'llm/prompt', 10)
        time.sleep(1.0)
        self.send_prompt()

    # The timer callback handles all logic of what to do when
    def on_response(self, msg):
        global PROMPT_HISTORY
        data = json.loads(msg.data)

        action = data['action']
        arg0 = data['arg0']
        arg1 = data['arg1']
        arg2 = data['arg2']
        if action == 'navigate':
            self.send_nav_goal(arg0, arg1, arg2)
            PROMPT_HISTORY += f"\n{action} {arg0} {arg1} {arg2}"
        elif action == 'open_gripper':
            self.send_arm_goal(self.open_gripper_client, Gripper.Goal())
            PROMPT_HISTORY += f"\n{action}"
        elif action == 'close_gripper':
            self.send_arm_goal(self.close_gripper_client, Gripper.Goal())
            PROMPT_HISTORY += f"\n{action}"
        elif action == 'move_arm':
            self.send_arm_goal(self.move_arm_client, MoveArm.Goal(x=float(arg0), y=float(arg1), z=float(arg2)))
            PROMPT_HISTORY += f"\n{action} {arg0} {arg1} {arg2}"
        elif action == 'drive':
            self.send_arm_goal(self.drive_client, Motion.Goal(distance=float(arg0), angle=float(arg1)))
            PROMPT_HISTORY += f"\n{action} {arg0} {arg1}"
        elif action == 'look_for_blocks':
            self.send_arm_goal(self.look_client, LookForBlocks.Goal())
            PROMPT_HISTORY += f"\n{action}"
        elif action == 'TaskComplete' :
            self.destroy_node()
            rclpy.shutdown()
        elif action == 'ResetArm' :
            self.send_arm_goal(self.arm_reset_client, Gripper.Goal())
            PROMPT_HISTORY += f"\n{action}"
        else :
            print("Invalid action")
            if action == 'TaskInvalid':
                print("Invalid action: this robot does not have the tools required to complete this action")
            self.destroy_node()
            rclpy.shutdown()

    def send_prompt(self):
        global SYSTEM_PROMPT
        global PROMPT_HISTORY
        prompt = SYSTEM_PROMPT + str(self.get_parameter('task').value) + PROMPT_HISTORY + FEEDBACK_HISTORY + TIMESTAMP_LABEL + str(self.get_clock().now().nanoseconds)
        self.publisher.publish(String(data=prompt))


    def send_nav_goal(self, x, y, w):
        # Send goal to navigation action server in this function

        # After navigation to target, set the state to whatever comes next
        # Manager may not be done after sending nav goal

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.w = float(w)

        self.action_client.wait_for_server()
        future = self.action_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)

        return future


    def feedback_callback(self, feedback_msg):
        self.get_logger().info('Feedback: {0}'.format(feedback_msg))

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected')
            return
        self.get_logger().info('Sent goal')
        goal_handle.get_result_async().add_done_callback(self.result_callback)

    def result_callback(self, future):
        global FEEDBACK_HISTORY
        FEEDBACK_HISTORY += f"\nnavigate success: {future.result().status == 4}"  # 4 = SUCCEEDED
        self.send_prompt()

    def send_arm_goal(self, client, goal_msg):
        client.wait_for_server()
        future = client.send_goal_async(goal_msg)
        future.add_done_callback(self.arm_goal_response_callback)

    def arm_goal_response_callback(self, future):
        future.result().get_result_async().add_done_callback(self.arm_result_callback)

    def arm_result_callback(self, future):
        global FEEDBACK_HISTORY
        result = future.result().result
        FEEDBACK_HISTORY += f"\narm action success: {result.success}"
        for color, p in zip(getattr(result, 'colors', []), getattr(result, 'positions', [])):
            FEEDBACK_HISTORY += f"\nfound {color} block at x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}"
        self.send_prompt()




def main():
    rclpy.init()
    node = LlmActionManager()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()
