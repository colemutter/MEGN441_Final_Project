"""Runs on the robot.

Publish a question on /llm/prompt, and the answer comes back on /llm/response.
Each question is sent to the laptop (llm_bridge_computer), which asks Gemini.
"""
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class LlmClient(Node):
    def __init__(self):
        super().__init__('llm_client')
        # Set this to your laptop's IP on the robot's hotspot.
        self.server_url = self.declare_parameter('server_url', 'http://192.168.149.100:8000').value
        self.publisher = self.create_publisher(String, 'llm/response', 10)
        self.create_subscription(String, 'llm/prompt', self.on_prompt, 10)
        self.get_logger().info(f'Sending prompts to {self.server_url}')

    def on_prompt(self, msg):
        self.get_logger().info(f'Prompt: {msg.data}')
        request = urllib.request.Request(self.server_url, data=msg.data.encode())
        try:
            with urllib.request.urlopen(request, timeout=300) as reply:
                answer = reply.read().decode()
        except Exception as e:
            answer = f'Error: could not reach laptop ({e})'

        self.get_logger().info(f'Answer: {answer}')
        self.publisher.publish(String(data=answer))


def main():
    rclpy.init()
    rclpy.spin(LlmClient())


if __name__ == '__main__':
    main()
