import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import subprocess


class GateMover(Node):
    def __init__(self):
        super().__init__('gate_mover')

        self.declare_parameter('world_name', 'default')
        self.declare_parameter('entity_name', 'gate')
        self.world_name = self.get_parameter('world_name').value
        self.entity_name = self.get_parameter('entity_name').value

        self.sub = self.create_subscription(
            PoseStamped,
            '/gate_pose',
            self.gate_pose_callback,
            10
        )

        self.get_logger().info(
            f"Gate Mover started! Listening to /gate_pose (world='{self.world_name}', entity='{self.entity_name}')."
        )

    def gate_pose_callback(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z
        qw = msg.pose.orientation.w
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z

        req = (
            f'name: "{self.entity_name}" '
            f'position: {{x: {x:.3f} y: {y:.3f} z: {z:.3f}}} '
            f'orientation: {{w: {qw:.3f} x: {qx:.3f} y: {qy:.3f} z: {qz:.3f}}}'
        )

        subprocess.Popen(
            [
                'gz', 'service',
                '-s', f'/world/{self.world_name}/set_pose',
                '--reqtype', 'gz.msgs.Pose',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '100',
                '--req', req
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )


def main(args=None):
    rclpy.init(args=args)
    node = GateMover()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
