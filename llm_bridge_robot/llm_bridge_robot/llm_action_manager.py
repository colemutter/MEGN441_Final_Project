#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
import json

SYSTEM_PROMPT = """You are a robot that has access to the following functions:
navigate: move the robot to a given x, y, and orientation (in that order and all floats)
TaskComplete: the task is complete

RESPONSE_FORMAT: You will always respond with a JSON object. Return only the JSON Object. No lables or extra text. It will always have all of the following keys:
action: the action name to perform
arg0: the first argument to the action write "None" if the action does not require an argument
arg1: the second argument to the action write "None" if the action does not require an argument
arg2: the third argument to the action write "None" if the action does not require an argument

YOUR OVERALL TASK TO COMPLETE:
"""

PROMPT_HISTORY = "\nACTION HISTORY:"

FEEDBACK_HISTORY = "\nFEEDBACK HISTORY:"

class LlmActionManager(Node):
    def __init__(self):
        super().__init__('llm_action_manager')

        self.declare_parameter('task', 'Move to the robot to pose 0.0, 0.0, 0.0')
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(String, 'llm/response', self.on_response, 10)
        self.publisher = self.create_publisher(String, 'llm/prompt', 10)
        self.send_prompt()

    # The timer callback handles all logic of what to do when
    def on_response(self, msg):
        data = json.loads(msg.data)

        action = data['action']
        arg0 = data['arg0']
        arg1 = data['arg1']
        arg2 = data['arg2']
        if action == 'navigate':
            self.send_nav_goal(arg0, arg1, arg2)
            global PROMPT_HISTORY
            PROMPT_HISTORY += f"\n{action} {arg0} {arg1} {arg2}"
        elif action == 'TaskComplete' :
            self.destroy_node()
            rclpy.shutdown()
        else :
            print("Invalid action")
            self.destroy_node()
            rclpy.shutdown()

    def send_prompt(self):
        global SYSTEM_PROMPT
        global PROMPT_HISTORY
        prompt = SYSTEM_PROMPT + str(self.get_parameter('task').value) + PROMPT_HISTORY + FEEDBACK_HISTORY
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
        FEEDBACK_HISTORY += f"\n{future.result().feedback.status_message}"




def main():
    rclpy.init()
    node = LlmActionManager()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()
