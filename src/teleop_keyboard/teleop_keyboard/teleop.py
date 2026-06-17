import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import termios
import tty

msg = """
Control Your Robot
---------------------------
w/s : forward/backward
a/d : left/right
space : stop
q : quit
"""

class Teleop(Node):

    def __init__(self):
        super().__init__('teleop_keyboard')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        self.linear = 0.0
        self.angular = 0.0

        self.speed = 0.15
        self.turn = 0.3

        print(msg)

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return key

    def run(self):
        try:
            while True:
                key = self.get_key()

                twist = Twist()

                if key == 'w':
                    self.linear = self.speed
                elif key == 's':
                    self.linear = -self.speed
                elif key == 'a':
                    self.angular = self.turn
                elif key == 'd':
                    self.angular = -self.turn
                elif key == ' ':
                    self.linear = 0.0
                    self.angular = 0.0
                elif key == 'q':
                    break

                twist.linear.x = self.linear
                twist.angular.z = self.angular

                self.publisher.publish(twist)

        except Exception as e:
            print(e)

def main():
    global settings
    settings = termios.tcgetattr(sys.stdin)

    rclpy.init()
    node = Teleop()
    node.run()

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()