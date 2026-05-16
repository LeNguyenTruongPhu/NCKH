from mpc_drone.high_mpc_locator import ensure_high_mpc_on_path

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

ensure_high_mpc_on_path()
from high_mpc.simulation.pendulum_v0 import Pendulum_v0  # noqa: E402


class GatePublisher(Node):
    def __init__(self):
        super().__init__('gate_publisher')

        # Khởi tạo pendulum giống simulation gốc
        pivot_point = np.array([2.0, 0.0, 3.0])
        self.pend = Pendulum_v0(pivot_point, dt=0.02)
        self.pend.reset()

        # Publish gate pose để Gazebo biết gate đang ở đâu
        self.gate_pub = self.create_publisher(
            PoseStamped,
            '/gate_pose',
            10
        )

        # Timer 50Hz (dt=0.02)
        self.timer = self.create_timer(0.02, self.update)

    def update(self):
        # Chạy pendulum một bước
        self.pend.run()

        # Lấy vị trí gate
        pos = self.pend.get_position()  # [x, y, z]
        euler = self.pend.get_euler()   # [roll, pitch, yaw]
        theta = euler[0]                # góc xoay của pendulum

        # Publish gate pose
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x = float(pos[0])
        msg.pose.position.y = float(pos[1])
        msg.pose.position.z = float(pos[2])

        # Quaternion từ theta (xoay quanh trục x)
        msg.pose.orientation.w = float(np.cos(theta / 2))
        msg.pose.orientation.x = float(np.sin(theta / 2))
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = 0.0

        self.gate_pub.publish(msg)

        self.get_logger().info(
            f"Gate pos=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) | theta={theta:.2f}rad"
        )


def main(args=None):
    rclpy.init(args=args)
    node = GatePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
