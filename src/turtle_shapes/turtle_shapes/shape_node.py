import threading
import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HELP = """
Type one of:
  heart
  rose
  star
  infinity
  lissajous
  spiral
  hexagon
  cardioid
  astroid
  squircle
  gerono
  epitrochoid
  hypotrochoid
  butterfly
  clear
  stop
  quit
"""

class ShapeNode(Node):
    def __init__(self):
        super().__init__('shapeNode')
        self.pub = self.create_publisher(String, 'shape', 10)
        self.get_logger().info("shapeNode ready. " + HELP)
        threading.Thread(target=self._stdin_loop, daemon=True).start()

    def _send(self, txt: str):
        msg = String()
        msg.data = txt.strip().lower()
        self.pub.publish(msg)
        self.get_logger().info(f"Sent command: {msg.data}")

    def _stdin_loop(self):
        for line in sys.stdin:
            cmd = line.strip().lower()
            if cmd in (
                'heart', 'rose', 'star', 'infinity', 'lissajous', 'spiral', 'hexagon',
                'cardioid', 'astroid', 'squircle', 'gerono', 'epitrochoid', 'hypotrochoid',
                'butterfly', 'clear', 'stop'
            ):
                self._send(cmd)
            elif cmd in ('q', 'quit', 'exit'):
                self.get_logger().info("Bye.")
                rclpy.shutdown()
                break
            else:
                self.get_logger().warn("Unknown command.\n" + HELP)

def main():
    rclpy.init()
    node = ShapeNode()
    rclpy.spin(node)
    node.destroy_node()

if __name__ == '__main__':
    main()
