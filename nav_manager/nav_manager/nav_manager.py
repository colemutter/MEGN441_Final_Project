#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from enum import Enum
from nav2_msgs.action import NavigateToPose
from rosbot_msgs.action import Pickup

# An enum allows you to use words instead of arbitrary
# numbers to represent your states
class State(Enum):
    INIT = 1
    NAVIGATE = 2
    PICK = 3
    PLACE = 4
    # You can add other states to represent other behaviors
    DONE = 5 # Temporarily added NEXT as a state

class NavManager(Node):
    def __init__(self):
        super().__init__('nav_manager')
        self.state = State.INIT # Initialize internal variable to represent state

        # The timer calls the timer_callback function 10 times a second.
        self.timer = self.create_timer(0.1, self.timer_callback)
        # Add subscribers, publishers, action clients, etc. in __init__

        # Can also declare some variables as parameters that can be called
        # from a launch file or the command line
        self.declare_parameter('goal_position', [15.3, -5.0, 0.0])
        self.declare_parameter('block_position', [0.2, 0.0, 0.0])

        goal_pos = self.get_parameter('goal_position').value
        block_pos = self.get_parameter('block_position').value

        # Keep track of whether bot is currently busy
        self.BUSY = False

        # Can use this finished variable to end the node once it is done
        self.finished = False

        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.hasBlock = False
        self.pickup_client = ActionClient(self, Pickup, 'pickup')

    # The timer callback handles all logic of what to do when
    def timer_callback(self):
        # Set state to BUSY while something is happening
        if self.BUSY:
            # If currently BUSY, do nothing
            return

        # Could just initialize your state to NAVIGATE
        # but this demonstrates state switching
        elif self.state is State.INIT:
            self.state = State.PICK
            self.BUSY = False

        elif self.state is State.NAVIGATE:
            self.send_nav_goal()
            self.BUSY = True

        elif self.state is State.PICK:
            print("Picking up block")
            self.send_pickup_goal(True)
            self.BUSY = True


        elif self.state is State.PLACE:
            print("Placing down block")
            self.send_pickup_goal(False)
            self.BUSY = True


        elif self.state is State.DONE:
            # Mark as finished and quit code
            self.finished = True

        # Include any other states in here that you wish
        # Timer callback should just handle switching between
        # other functionality

    def send_nav_goal(self):
        # Send goal to navigation action server in this function

        # After navigation to target, set the state to whatever comes next
        # Manager may not be done after sending nav goal

        destination = 'goal_position' if self.hasBlock else 'block_position'

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = self.get_parameter(destination).value[0]
        goal_msg.pose.pose.position.y = self.get_parameter(destination).value[1]
        goal_msg.pose.pose.orientation.w = self.get_parameter(destination).value[2]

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
            self.BUSY = False
            return
        self.get_logger().info('Sent goal')
        goal_handle.get_result_async().add_done_callback(self.result_callback)

    def result_callback(self, future):
        self.get_logger().info('We did it!')
        self.state = State.PLACE if self.hasBlock else State.PICK
        self.BUSY = False

    def send_pickup_goal(self, pickup):
        # True = pick up the block, False = put it down
        goal_msg = Pickup.Goal()
        goal_msg.data = pickup
        self.pickup_client.wait_for_server()
        future = self.pickup_client.send_goal_async(goal_msg)
        future.add_done_callback(self.pickup_response_callback)

    def pickup_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Pickup goal rejected')
            self.BUSY = False
            return
        goal_handle.get_result_async().add_done_callback(self.pickup_result_callback)

    def pickup_result_callback(self, future):
        if self.state is State.PICK:
            self.hasBlock = True
            self.state = State.NAVIGATE
        else:
            self.state = State.DONE
        self.BUSY = False

def main():
    rclpy.init()
    node = NavManager()
    while rclpy.ok() and not node.finished:
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()
