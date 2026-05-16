from mpc_drone.high_mpc_locator import ensure_high_mpc_on_path, mpc_v1_so_path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import VehicleOdometry, OffboardControlMode, VehicleCommand, TrajectorySetpoint

high_mpc_root = ensure_high_mpc_on_path()
from high_mpc.mpc.mpc import MPC  # noqa: E402


class MPCNodePX4(Node):
    def __init__(self):
        super().__init__('mpc_node_px4')

        plan_T = 2.0
        plan_dt = 0.1
        self._N = int(plan_T / plan_dt)
        so_path = mpc_v1_so_path(high_mpc_root)
        self.mpc = MPC(T=plan_T, dt=plan_dt, so_path=so_path)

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

    def timer_callback(self):
        # 1. Publish offboard mode TRƯỚC
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

        # 2. Publish trajectory TRƯỚC
        traj = TrajectorySetpoint()
        traj.position = [0.0, 0.0, -2.0]
        traj.yaw = 0.0
        traj.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.traj_pub.publish(traj)

        # 3. Chờ 10 giây mới arm (counter == 100)
        if self.counter == 100:
            self.set_offboard_mode()  # set offboard TRƯỚC
        
        if self.counter == 110:
            self.arm()  # arm SAU 1 giây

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
        # PX4 dùng NED, đổi z sang z-up cho MPC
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

        goal_pos = [0.0, 0.0, 2.0]
        quad_sT = goal_pos + [1.0, 0.0, 0.0, 0.0] + [0.0, 0.0, 0.0]

        gate_pos = goal_pos
        one_step = quad_sT + gate_pos
        plan_pend_traj = one_step * self._N

        ref_traj = quad_s0 + plan_pend_traj + quad_sT
        opt_u, _ = self.mpc.solve(ref_traj)

        # Gửi lên PX4 (NED: z âm = bay lên)
        traj = TrajectorySetpoint()
        traj.position = [0.0, 0.0, -2.0]
        traj.yaw = 0.0
        traj.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.traj_pub.publish(traj)

        self.get_logger().info(
            f"pos=({x:.2f}, {y:.2f}, {z:.2f}) | thrust={float(opt_u[0]):.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = MPCNodePX4()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
