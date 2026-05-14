import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import sys, termios, tty, select


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')

        self.pub = self.create_publisher(Float64MultiArray, '/ee_target', 10)

        # Initial values
        self.l_x = 0.4
        self.l_y = 0.0
        self.r_x = 0.4
        self.r_y = 0.0

        self.step = 0.05
        self.rate = 0.05

        self.get_logger().info("Keyboard control started")
        self.get_logger().info("WSAD → left | Arrow keys → right")

        self.timer = self.create_timer(self.rate, self.update)

    # -----------------------
    # Non-blocking key reader
    # -----------------------
    def get_key(self):

        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.01)

        if rlist:
            key = sys.stdin.read(1)

            if key == '\x1b':  # arrow key sequence
                key += sys.stdin.read(2)
        else:
            key = None

        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

        return key

    # -----------------------
    # Update loop
    # -----------------------
    def update(self):

        key = self.get_key()

        if key is None:
            return

        # -------- LEFT ARM --------
        if key == 'd':
            self.l_x += self.step
        elif key == 'a':
            self.l_x -= self.step
        elif key == 'w':
            self.l_y += self.step
        elif key == 's':
            self.l_y -= self.step

        # -------- RIGHT ARM --------
        elif key == '\x1b[D':   # UP
            self.r_x -= self.step
        elif key == '\x1b[C':   # DOWN
            self.r_x += self.step
        elif key == '\x1b[A':   # RIGHT
            self.r_y += self.step
        elif key == '\x1b[B':   # LEFT
            self.r_y -= self.step

        # -------- PUBLISH ARRAY --------
        msg = Float64MultiArray()

        self.l_x = max(-0.5, min(0.5, self.l_x))
        self.l_y = max(0.15, min(0.6, self.l_y))
        self.r_x = max(-0.5, min(0.5, self.r_x))
        self.r_y = max(0.15, min(0.6, self.r_y))
        
        msg.data = [self.l_x, self.l_y, self.r_x, self.r_y]

        self.pub.publish(msg)

        self.get_logger().info(
            f"L({self.l_x:.2f}, {self.l_y:.2f}) | "
            f"R({self.r_x:.2f}, {self.r_y:.2f})"
        )


def main():
    rclpy.init()

    node = KeyboardTeleop()

    node.settings = termios.tcgetattr(sys.stdin)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, node.settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()