import sys
sys.path.append("/home/dinhhung/Videos/mo_phong/high_mpc")

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped

from px4_msgs.msg import VehicleOdometry, OffboardControlMode, VehicleCommand, TrajectorySetpoint

from high_mpc.mpc.mpc import MPC


class MPCNodePX4Gate(Node):
    def __init__(self):
        super().__init__('mpc_node_px4_gate')

        plan_T = 2.0
        plan_dt = 0.1
        self._N = int(plan_T / plan_dt)
        so_path = "/home/dinhhung/Videos/mo_phong/high_mpc/high_mpc/mpc/saved/mpc_v1.so"
        self.mpc = MPC(T=plan_T, dt=plan_dt, so_path=so_path)

        self.gate_pos = [2.0, 0.0, 2.0]

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.sub = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_callback,
            qos
        )

        self.gate_sub = self.create_subscription(
            PoseStamped,
            '/gate_pose',
            self.gate_callback,
            10
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            qos
        )

        self.traj_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            qos
        )

        self.cmd_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            qos
        )

        self.timer = self.create_timer(0.1, self.timer_callback)
        self.counter = 0

    def gate_callback(self, msg):
        self.gate_pos = [
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z
        ]

    def timer_callback(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

        traj = TrajectorySetpoint()
        traj.position = [0.0, 0.0, -2.0]
        traj.yaw = 0.0
        traj.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.traj_pub.publish(traj)

        if self.counter == 100:
            self.set_offboard_mode()

        if self.counter == 110:
            self.arm()

        self.counter += 1

    def arm(self):
        msg = VehicleCommand()
        msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 1.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)
        self.get_logger().info("ARM command sent")

    def set_offboard_mode(self):
        msg = VehicleCommand()
        msg.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        msg.param1 = 1.0
        msg.param2 = 6.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)
        self.get_logger().info("Offboard mode set")

    def odom_callback(self, msg):
        x  = msg.position[0]
        y  = msg.position[1]
        z  = -msg.position[2]

        qw = msg.q[0]
        qx = msg.q[1]
        qy = msg.q[2]
        qz = msg.q[3]

        vx = msg.velocity[0]
        vy = msg.velocity[1]
        vz = -msg.velocity[2]

        quad_s0 = [x, y, z, qw, qx, qy, qz, vx, vy, vz]

        gate_pos = self.gate_pos

        # ✅ Goal SAU gate: bay tiếp 2m qua gate
        goal_pos = [gate_pos[0] + 2.0, gate_pos[1], gate_pos[2]]

        quad_sT = goal_pos + [1.0, 0.0, 0.0, 0.0] + [0.0, 0.0, 0.0]
        one_step = quad_sT + gate_pos
        plan_pend_traj = one_step * self._N
        ref_traj = quad_s0 + plan_pend_traj + quad_sT

        opt_u, _ = self.mpc.solve(ref_traj)

        # ✅ Gửi goal SAU gate lên PX4
        traj = TrajectorySetpoint()
        traj.position = [goal_pos[0], goal_pos[1], -goal_pos[2]]  # NED
        traj.yaw = 0.0
        traj.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.traj_pub.publish(traj)

        self.get_logger().info(
            f"pos=({x:.2f},{y:.2f},{z:.2f}) | "
            f"gate=({gate_pos[0]:.2f},{gate_pos[1]:.2f},{gate_pos[2]:.2f}) | "
            f"goal=({goal_pos[0]:.2f},{goal_pos[2]:.2f}) | "
            f"thrust={float(opt_u[0]):.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = MPCNodePX4Gate()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()