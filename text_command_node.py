import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import re
import math
import tf_transformations

class TextCommandNode(Node):
    def __init__(self):
        super().__init__('text_command_node')

        # Subscriber for text commands (from voice or text)
        self.sub_cmd = self.create_subscription(
            String, '/voice_command', self.command_cb, 10
        )

        # Publisher for velocity commands
        self.pub_twist = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscriber for odometry to track movement
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_cb, 10
        )

        # State variables for motion control
        self.current_pose = None
        self.start_pose = None
        self.target = None
        self.speed = None
        self.timer = None

        # To ignore repeated commands
        self.last_command = None

        # Queue for chained commands
        self.command_queue = []

        self.get_logger().info(
            'TextCommandNode ready: publish commands on /voice_command'
        )

    def odom_cb(self, msg: Odometry):
        self.current_pose = msg.pose.pose

    def command_cb(self, msg: String):
        cmd_line = msg.data.lower().strip()
        # Ignore if motion is ongoing or repeated
        if cmd_line == self.last_command or self.timer is not None:
            return
        if self.current_pose is None:
            self.get_logger().warn('No odom data yet; cannot execute command')
            return

        # Split on 'then' to process command sequences
        cmds = [s.strip() for s in re.split(r"\bthen\b", cmd_line) if s.strip()]
        if not cmds:
            self.get_logger().warn(f'Unrecognized command: "{cmd_line}"')
            return

        self.command_queue = cmds
        self.last_command = cmd_line
        self._start_next_command()

    def _start_next_command(self):
        if not self.command_queue:
            self.last_command = None
            return

        cmd = self.command_queue.pop(0)

        # Regex for move X meter(s) forward/backward or "[forward/backward] X"
        m = re.match(r'(move|forward|backward)\s*(\d+(\.\d+)?)?\s*(meters?|m)?\s*(forward|backward)?', cmd)
        if m:
            # Determine direction and distance
            dist = float(m.group(2) or 0)
            direction = m.group(1)
            if direction == 'forward' or (m.group(5) == 'forward'):
                speed = 0.2
            elif direction == 'backward' or (m.group(5) == 'backward'):
                speed = -0.2
            else:
                self.get_logger().warn(f'Unknown direction in "{cmd}"')
                self._start_next_command()
                return
            if dist == 0:
                self.get_logger().warn(f'Missing distance in command "{cmd}"')
                self._start_next_command()
                return
            self.start_pose = self.current_pose
            self.target = abs(dist)
            self.speed = speed
            self.start_motion(linear=self.speed, angular=0.0, check_fn=self._check_distance)
            self.get_logger().info(f'Start moving {dist}m {direction}')
            return

        # Support natural language: "left", "right", "turn left", "turn right"
        if 'left' in cmd or 'right' in cmd or 'turn' in cmd:
            angle = math.pi / 2  # 90 degrees
            direction = 'left' if 'left' in cmd else 'right'
            self.start_pose = self.current_pose
            self.target = angle
            self.speed = 0.5 if direction == 'left' else -0.5
            self.start_motion(linear=0.0, angular=self.speed, check_fn=self._check_yaw)
            self.get_logger().info(f'Start turning {direction}')
            return

        self.get_logger().warn(f'Unrecognized command: "{cmd}"')
        # Skip to next command in queue (if any)
        self._start_next_command()

    def start_motion(self, linear: float, angular: float, check_fn):
        # Cancel any existing timer
        if self.timer:
            self.timer.cancel()

        # Publish first command immediately
        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        self.pub_twist.publish(twist)

        # Start periodic timer
        self.timer = self.create_timer(
            0.1, lambda: self._on_timer(twist, check_fn)
        )

    def _on_timer(self, twist: Twist, check_fn):
        if check_fn():
            # Stop motion
            self.timer.cancel()
            self.timer = None
            self.pub_twist.publish(Twist())
            self.get_logger().info('Motion completed')
            # Start next in queue, if available
            self._start_next_command()
        else:
            self.pub_twist.publish(twist)

    def _check_distance(self) -> bool:
        dx = self.current_pose.position.x - self.start_pose.position.x
        dy = self.current_pose.position.y - self.start_pose.position.y
        return math.hypot(dx, dy) >= self.target

    def _check_yaw(self) -> bool:
        q0 = self.start_pose.orientation
        q1 = self.current_pose.orientation
        _, _, yaw0 = tf_transformations.euler_from_quaternion([q0.x, q0.y, q0.z, q0.w])
        _, _, yaw = tf_transformations.euler_from_quaternion([q1.x, q1.y, q1.z, q1.w])
        delta = abs(((yaw - yaw0 + math.pi) % (2 * math.pi)) - math.pi)
        return delta >= self.target

def main(args=None):
    rclpy.init(args=args)
    node = TextCommandNode()
    try:
        rclpy.spin(node)
    finally:
        if node.timer:
            node.timer.cancel()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

