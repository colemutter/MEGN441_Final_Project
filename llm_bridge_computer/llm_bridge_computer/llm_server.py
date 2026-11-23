
from http.server import BaseHTTPRequestHandler, HTTPServer

import rclpy
from google import genai
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('llm_server')
    port = node.declare_parameter('port', 8000).value
    model = node.declare_parameter('model', 'gemini-3.5-flash-lite').value
    client = genai.Client()

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            # The request body is just the prompt text.
            prompt = self.rfile.read(int(self.headers['Content-Length'])).decode()
            node.get_logger().info(f'Prompt: {prompt}')

            try:
                answer = client.models.generate_content(model=model, contents=prompt).text
            except Exception as e:
                answer = f'Error: {e}'

            node.get_logger().info(f'Answer: {answer}')
            self.send_response(200)
            self.end_headers()
            self.wfile.write(answer.encode())

    node.get_logger().info(f'Listening for the robot on port {port}')
    HTTPServer(('0.0.0.0', port), Handler).serve_forever()


if __name__ == '__main__':
    main()
