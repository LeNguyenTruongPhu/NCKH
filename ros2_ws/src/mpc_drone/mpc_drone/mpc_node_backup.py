from mpc_drone.high_mpc_locator import ensure_high_mpc_on_path, mpc_v1_so_path

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

# ✅ Đổi import này (bỏ "high_mpc." đầu tiên)
high_mpc_root = ensure_high_mpc_on_path()
from high_mpc.mpc.mpc import MPC  # noqa: E402


class MPCNode(Node):
    def __init__(self):
        super().__init__('mpc_node_backup')

        plan_T = 2.0
        plan_dt = 0.1
        self._N = int(plan_T / plan_dt)  # = 20
        so_path = mpc_v1_so_path(high_mpc_root)

        self.mpc = MPC(T=plan_T, dt=plan_dt, so_path=so_path)

        self.sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,   # ✅ Sửa tên cho khớp
            10
        )

        self.pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z
        q = msg.pose.pose.orientation

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        vz = msg.twist.twist.linear.z

        # current state (10 phần tử)
        quad_s0 = [x, y, z, q.w, q.x, q.y, q.z, vx, vy, vz]

        # goal state (10 phần tử) - drone bay lên z=1m
        goal_pos = [0.0, 0.0, 1.0]
        quad_sT = goal_pos + [1.0, 0.0, 0.0, 0.0] + [0.0, 0.0, 0.0]

        # fake pendulum trajectory: N=20 bước, mỗi bước 13 phần tử
        # 13 = s_dim(10) + 3 (gate position x,y,z)
        # Dùng goal_pos làm gate position cố định
        gate_pos = goal_pos  # [x, y, z] của gate
        one_step = quad_sT + gate_pos  # 10 + 3 = 13 phần tử
        plan_pend_traj = one_step * self._N  # 13 * 20 = 260 phần tử

        # ghép lại: 10 + 260 + 10 = 280 phần tử
        ref_traj = quad_s0 + plan_pend_traj + quad_sT

        opt_u, _ = self.mpc.solve(ref_traj)

        cmd = Twist()
        cmd.linear.z = float(opt_u[0])
        cmd.angular.x = float(opt_u[1])
        cmd.angular.y = float(opt_u[2])
        cmd.angular.z = float(opt_u[3])

        self.pub.publish(cmd)
        self.get_logger().info(f"Published cmd: z={cmd.linear.z:.3f}")
    
def main(args=None):
    rclpy.init(args=args)
    node = MPCNode()
    rclpy.spin(node)
    node.destroy_node()   # ✅ cleanup đúng cách
    rclpy.shutdown()


if __name__ == "__main__":
    main()
