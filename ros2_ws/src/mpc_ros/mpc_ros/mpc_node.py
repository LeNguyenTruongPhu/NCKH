import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped

class MPCNode(Node):

    def __init__(self):
        super().__init__('mpc_node')

        self.pose = None
        self.vel = None

        self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            10)

        self.publisher = self.create_publisher(
            TwistStamped,
            '/cmd_vel',
            10)

        self.timer = self.create_timer(0.02, self.control_loop)

    def pose_callback(self, msg):
        self.pose = msg

    def control_loop(self):
        if self.pose is None:
            return

        x = self.pose.pose.position.x
        y = self.pose.pose.position.y
        z = self.pose.pose.position.z

        # Tạm thời hover test
        cmd = TwistStamped()
        cmd.twist.linear.z = 0.5

        self.publisher.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = MPCNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
