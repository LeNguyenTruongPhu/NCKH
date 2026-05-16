from __future__ import annotations

from mpc_drone.high_mpc_locator import ensure_high_mpc_on_path, mpc_v1_so_path

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Twist

high_mpc_root = ensure_high_mpc_on_path()
from high_mpc.mpc.mpc import MPC  # noqa: E402


class MPCGateNode(Node):
    def __init__(self) -> None:
        super().__init__('mpc_node_gate')

        self.declare_parameter('plan_T', 2.0)
        self.declare_parameter('plan_dt', 0.1)
        self.declare_parameter('gate_offset_x', 2.0)
        self.declare_parameter('pass_radius', 0.4)

        plan_T = float(self.get_parameter('plan_T').value)
        plan_dt = float(self.get_parameter('plan_dt').value)
        self._N = int(plan_T / plan_dt)

        so_path = mpc_v1_so_path(high_mpc_root)
        self.mpc = MPC(T=plan_T, dt=plan_dt, so_path=so_path)

        self.gate_pos = np.array([2.0, 0.0, 2.0], dtype=float)

        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PoseStamped, '/gate_pose', self.gate_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.gate_offset_x = float(self.get_parameter('gate_offset_x').value)
        self.pass_radius = float(self.get_parameter('pass_radius').value)

    def gate_callback(self, msg: PoseStamped) -> None:
        self.gate_pos = np.array(
            [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
            dtype=float,
        )

    def odom_callback(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        vel = msg.twist.twist.linear

        quad_s0 = [
            float(pos.x),
            float(pos.y),
            float(pos.z),
            float(q.w),
            float(q.x),
            float(q.y),
            float(q.z),
            float(vel.x),
            float(vel.y),
            float(vel.z),
        ]

        drone_pos = np.array([pos.x, pos.y, pos.z], dtype=float)
        to_gate = self.gate_pos - drone_pos
        gate_dist = float(np.linalg.norm(to_gate))

        if gate_dist > self.pass_radius:
            target_pos = self.gate_pos
        else:
            target_pos = np.array(
                [self.gate_pos[0] + self.gate_offset_x, self.gate_pos[1], self.gate_pos[2]],
                dtype=float,
            )

        quad_sT = (
            [float(target_pos[0]), float(target_pos[1]), float(target_pos[2])]
            + [1.0, 0.0, 0.0, 0.0]
            + [0.0, 0.0, 0.0]
        )

        gate_pos = [float(self.gate_pos[0]), float(self.gate_pos[1]), float(self.gate_pos[2])]
        one_step = quad_sT + gate_pos
        plan_pend_traj = one_step * self._N
        ref_traj = quad_s0 + plan_pend_traj + quad_sT

        opt_u, _ = self.mpc.solve(ref_traj)

        cmd = Twist()
        cmd.linear.z = float(opt_u[0])
        cmd.angular.x = float(opt_u[1])
        cmd.angular.y = float(opt_u[2])
        cmd.angular.z = float(opt_u[3])
        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MPCGateNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

