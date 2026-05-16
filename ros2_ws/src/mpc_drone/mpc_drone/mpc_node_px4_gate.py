"""MPC node bay theo waypoints (= gate centers) với vision correction.

Phases:
  TAKEOFF  - giữ x,y hiện tại, climb thẳng đến takeoff_z (drone không bị xoay vòng).
  NAVIGATE - MPC tracking waypoint hiện tại; nếu camera phát hiện gate gần waypoint
             thì dùng tọa độ vision thay cho tọa độ deterministic (vision-guided).
  LAND     - sau khi qua waypoint cuối, gửi VEHICLE_CMD_NAV_LAND.

Waypoints được sinh deterministic theo seed và phải khớp với gate_spawner. Khi gate
trong tầm camera, /gate_pose từ gate_detector sẽ override tọa độ -> drone tự căn lề
xuyên qua hole bằng vision.
"""

from mpc_drone.high_mpc_locator import ensure_high_mpc_on_path, mpc_v1_so_path
from mpc_drone.gate_spawner import (
    make_gate_positions_ned,
    load_gate_positions_yaml,
)

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleOdometry, OffboardControlMode, VehicleCommand, TrajectorySetpoint

high_mpc_root = ensure_high_mpc_on_path()
from high_mpc.mpc.mpc import MPC  # noqa: E402


class MPCNodePX4Gate(Node):
    def __init__(self):
        super().__init__('mpc_node_px4_gate')

        self.declare_parameter('timer_dt', 0.02)
        self.declare_parameter('offboard_after_s', 1.0)
        self.declare_parameter('arm_after_s', 3.5)   # tăng để PX4 ổn định mode trước khi arm
        self.declare_parameter('lookahead', 5)          # setpoint cách 0.5s tương lai
        self.declare_parameter('goal_offset_x', 2.0)
        self.declare_parameter('takeoff_z', 2.0)        # độ cao hover trước khi đi gate
        self.declare_parameter('takeoff_tol', 0.3)      # sai số tới hạn để kết thúc takeoff
        self.declare_parameter('landing_distance', 5.0)   # m, drone bay forward sau gate cuối rồi mới đáp
        # Pass-through detection (3D). Gate hole = 2.0m -> bán kính 1.0m, dùng 0.8 làm yêu cầu xuyên.
        self.declare_parameter('gate_radius', 0.8)
        self.declare_parameter('overshoot_distance', 6.0)  # quá gate mà chưa xuyên thì coi là MISSED và đi tiếp
        self.declare_parameter('target_speed', 0.5)     # m/s chậm hơn để bám gate chính xác
        # Phải khớp với gate_spawner để waypoint trong MPC trùng gate trong Gazebo.
        self.declare_parameter('gates_yaml', '')   # ưu tiên YAML manual (giống gate_spawner)
        self.declare_parameter('num_gates', 20)
        self.declare_parameter('north_min', 8.0)
        self.declare_parameter('north_max', 320.0)
        self.declare_parameter('east_max', 5.0)
        self.declare_parameter('height_min', 1.8)
        self.declare_parameter('height_max', 3.5)
        self.declare_parameter('min_gap', 14.0)
        self.declare_parameter('seed', 42)
        # Vision correction: chỉ tin /gate_pose khi gate ở RẤT GẦN -> camera detect chính xác.
        self.declare_parameter('vision_max_dist', 3.0)  # giảm: vision noise khi gate xa
        self.declare_parameter('vision_blend', 0.2)     # giảm: chủ yếu tin waypoint, vision chỉ tinh chỉnh nhẹ
        # Yaw control: drone rẽ thực sự thay vì trôi ngang
        self.declare_parameter('yaw_lookahead', 2.0)    # m, look-ahead point past gate để tính yaw
        self.declare_parameter('yaw_rate_max', 0.6)     # rad/s, slew-rate giới hạn yaw không snap

        plan_T = 2.0
        plan_dt = 0.1
        self._N = int(plan_T / plan_dt)

        so_path = mpc_v1_so_path(high_mpc_root)
        self.mpc = MPC(T=plan_T, dt=plan_dt, so_path=so_path)

        self.timer_dt = float(self.get_parameter('timer_dt').value)
        self.offboard_after_s = float(self.get_parameter('offboard_after_s').value)
        self.arm_after_s = float(self.get_parameter('arm_after_s').value)
        self.lookahead = int(self.get_parameter('lookahead').value)
        self.goal_offset_x = float(self.get_parameter('goal_offset_x').value)
        self.takeoff_z = float(self.get_parameter('takeoff_z').value)
        self.takeoff_tol = float(self.get_parameter('takeoff_tol').value)
        self.landing_distance = float(self.get_parameter('landing_distance').value)
        self.gate_radius = float(self.get_parameter('gate_radius').value)
        self.overshoot_distance = float(self.get_parameter('overshoot_distance').value)
        self.target_speed = float(self.get_parameter('target_speed').value)
        self.vision_max_dist = float(self.get_parameter('vision_max_dist').value)
        self.vision_blend = float(self.get_parameter('vision_blend').value)
        self.yaw_lookahead = float(self.get_parameter('yaw_lookahead').value)
        self.yaw_rate_max = float(self.get_parameter('yaw_rate_max').value)
        self._yaw_setpoint = 0.0  # cập nhật dần trong odom_callback (slew-rate)

        gates_yaml = str(self.get_parameter('gates_yaml').value)
        self.gates = load_gate_positions_yaml(gates_yaml) if gates_yaml else None
        if self.gates:
            self.get_logger().info(
                f"Loaded {len(self.gates)} waypoints từ YAML (giữ nguyên duplicates "
                f"để hỗ trợ loop): {gates_yaml}"
            )
        else:
            if gates_yaml:
                self.get_logger().warn(
                    f"YAML không đọc được ({gates_yaml}), fallback sang random."
                )
            self.gates = make_gate_positions_ned(
                num_gates=int(self.get_parameter('num_gates').value),
                north_min=float(self.get_parameter('north_min').value),
                north_max=float(self.get_parameter('north_max').value),
                east_max=float(self.get_parameter('east_max').value),
                height_min=float(self.get_parameter('height_min').value),
                height_max=float(self.get_parameter('height_max').value),
                seed=int(self.get_parameter('seed').value),
                min_gap=float(self.get_parameter('min_gap').value),
            )
        # Append virtual landing waypoint: cách gate cuối landing_distance về phía bắc,
        # ở east=0 (giữa hành lang), up=takeoff_z. Drone tự bay tới đây rồi LAND.
        if self.gates and self.landing_distance > 0.5:
            last = self.gates[-1]
            landing_wp = (last[0] + self.landing_distance, 0.0, self.takeoff_z)
            self.gates.append(landing_wp)
            self.get_logger().info(
                f"Added virtual landing waypoint at "
                f"(north={landing_wp[0]:.1f}, east=0.0, up={landing_wp[2]:.1f}) "
                f"— {self.landing_distance:.0f}m sau gate cuối"
            )
        self.get_logger().info(f"Waypoint list (NED north,east,up): {self.gates}")

        # Vision: tọa độ gate đang được camera nhìn thấy (None nếu chưa có)
        self._vision_gate = None  # (x, y, z) NED north/east/up

        self.current_idx = 0
        self.counter = 0
        self._next = [0.0, 0.0, self.takeoff_z]
        self._cur_xy = [0.0, 0.0]   # cập nhật trong odom_callback, dùng làm setpoint khi takeoff

        self._takeoff_done = False
        self._all_passed = False
        self._land_sent = False

        qos_in = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_out = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry', self.odom_callback, qos_in,
        )
        self.create_subscription(
            PoseStamped, '/gate_pose', self.vision_callback, 10,
        )
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_out,
        )
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_out,
        )
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_out,
        )

        self.create_timer(self.timer_dt, self.timer_callback)

    def timer_callback(self):
        ts = int(self.get_clock().now().nanoseconds / 1000)

        if self._all_passed:
            if not self._land_sent and (self.counter % 25 == 0):
                self.land()
                self._land_sent = True
            self.counter += 1
            return

        ocm = OffboardControlMode()
        ocm.position = True
        ocm.timestamp = ts
        self.offboard_pub.publish(ocm)

        traj = TrajectorySetpoint()
        # Phải ép Python float (TrajectorySetpoint không nhận numpy.float32)
        traj.position = [float(self._next[0]), float(self._next[1]), float(-self._next[2])]
        # Trong takeoff giữ yaw=0; sau takeoff drone rẽ về phía gate
        traj.yaw = float(self._yaw_setpoint) if self._takeoff_done else 0.0
        traj.timestamp = ts
        self.traj_pub.publish(traj)

        t_s = self.counter * self.timer_dt
        if t_s >= self.offboard_after_s and (self.counter % 25 == 0):
            self.set_offboard_mode()
        if t_s >= self.arm_after_s and (self.counter % 25 == 0):
            self.arm()

        self.counter += 1

    def odom_callback(self, msg):
        # Cast về Python float (msg.position là numpy.float32)
        x = float(msg.position[0])   # NED north
        y = float(msg.position[1])   # NED east
        z = float(-msg.position[2])  # up

        self._cur_xy = [x, y]

        # ===== PHASE: TAKEOFF =====
        if not self._takeoff_done:
            # Lưu tọa độ ban đầu lần đầu odom (tránh dùng x,y hiện tại bị wobble)
            if not hasattr(self, '_takeoff_start_xy'):
                self._takeoff_start_xy = (x, y)
                self.get_logger().info(
                    f"TAKEOFF START @ ({x:.2f}, {y:.2f}, {z:.2f}) -> climb tới z={self.takeoff_z}"
                )
            if z >= self.takeoff_z - self.takeoff_tol:
                self._takeoff_done = True
                self.get_logger().info(
                    f"TAKEOFF DONE @ z={z:.2f}m, bắt đầu navigate qua {len(self.gates)} gate"
                )
            else:
                # Setpoint cố định = tọa độ start + takeoff_z. Không phụ thuộc x,y wobble.
                self._next = [
                    self._takeoff_start_xy[0],
                    self._takeoff_start_xy[1],
                    self.takeoff_z,
                ]
                return

        # ===== PHASE: ALL DONE =====
        if self._all_passed:
            return

        # ===== Vision correction: nếu camera thấy gate gần waypoint hiện tại,
        # blend tọa độ vision vào tọa độ deterministic =====
        wp = list(self.gates[self.current_idx])  # waypoint từ seed
        gate = list(wp)
        if self._vision_gate is not None:
            vx_v, vy_v, vz_v = self._vision_gate
            # Chỉ tin vision khi gate phía trước drone (north > x) và gần waypoint
            if vx_v > x - 0.5:
                d_wp = math.sqrt(
                    (vx_v - wp[0])**2 + (vy_v - wp[1])**2 + (vz_v - wp[2])**2
                )
                if d_wp <= self.vision_max_dist:
                    a = self.vision_blend
                    gate = [
                        (1 - a) * wp[0] + a * vx_v,
                        (1 - a) * wp[1] + a * vy_v,
                        (1 - a) * wp[2] + a * vz_v,
                    ]

        # ===== Pass detection: 3D ball — chấp nhận drone đến gần waypoint từ MỌI hướng
        #   (cần thiết cho loop maneuver: drone bay backward qua hole trên rồi forward lại)
        dn = x - gate[0]               # signed north distance
        de = abs(y - gate[1])
        du = abs(z - gate[2])
        dist3d = math.sqrt((x - gate[0])**2 + (y - gate[1])**2 + (z - gate[2])**2)
        through = dist3d < self.gate_radius
        # Overshoot: hết thời gian (>30s ở waypoint này) hoặc dn vượt quá xa về 1 trong 2 hướng
        # mà drone không gần waypoint.
        if not hasattr(self, '_wp_start_time'):
            self._wp_start_time = self.get_clock().now().nanoseconds / 1e9
        elapsed = self.get_clock().now().nanoseconds / 1e9 - self._wp_start_time
        # Overshoot CHỈ khi:
        #   - Drone đã ở waypoint > 30s mà vẫn xa (kẹt)
        #   - Drone vượt qua phía bắc của gate >overshoot_distance VÀ đã active >5s
        # Không xét khoảng cách 2 chiều (drone south of gate = đang approach, không phải miss)
        overshot = (
            (dist3d > self.gate_radius * 4 and elapsed > 30.0)
            or (dn > self.overshoot_distance and elapsed > 5.0)
        )
        if through or overshot:
            tag = "PASSED" if through else "MISSED"
            self.get_logger().info(
                f"{tag} gate {self.current_idx}/{len(self.gates)} @ "
                f"pos=({x:.2f},{y:.2f},{z:.2f}) gate=({gate[0]:.2f},{gate[1]:.2f},{gate[2]:.2f}) "
                f"dist3d={dist3d:.2f} elapsed={elapsed:.1f}s"
            )
            self.current_idx += 1
            self._vision_gate = None
            self._wp_start_time = self.get_clock().now().nanoseconds / 1e9
            if self.current_idx >= len(self.gates):
                self._all_passed = True
                self.get_logger().info("Đã qua hết gate -> LAND")
                return
            gate = list(self.gates[self.current_idx])

        # Goal = waypoint kế tiếp (nếu có) hoặc extrapolate phía trước
        if self.current_idx + 1 < len(self.gates):
            goal = list(self.gates[self.current_idx + 1])
        else:
            goal = [gate[0] + self.goal_offset_x, gate[1], gate[2]]

        # ===== Yaw setpoint: drone rẽ về phía look-ahead point (yaw_lookahead m sau gate) =====
        # Nếu drone đã rất gần gate, yaw sang gate kế (goal) để bắt đầu xoay sớm.
        if x < gate[0] - 0.5:
            # còn xa gate -> hướng về phía look-ahead (xuyên qua gate)
            look_x = gate[0] + self.yaw_lookahead
            look_y = gate[1]
        else:
            # đã gần/qua gate -> hướng về gate kế
            look_x = goal[0]
            look_y = goal[1]
        dx = look_x - x
        dy = look_y - y
        if dx*dx + dy*dy > 0.04:
            yaw_target = math.atan2(dy, dx)
            # Slew-rate giới hạn -> drone không snap yaw
            err = math.atan2(math.sin(yaw_target - self._yaw_setpoint),
                             math.cos(yaw_target - self._yaw_setpoint))
            max_step = self.yaw_rate_max * self.timer_dt * 5  # odom ~50Hz cập nhật
            err = max(-max_step, min(max_step, err))
            self._yaw_setpoint += err

        qw, qx, qy, qz = msg.q
        vx = msg.velocity[0]
        vy = msg.velocity[1]
        vz = -msg.velocity[2]

        quad_s0 = [x, y, z, qw, qx, qy, qz, vx, vy, vz]

        # ===== Trajectory plan =====
        # Nếu drone CHƯA vượt qua gate (dn < -0.5): dùng tunnel approach 6m để căn lề.
        # Nếu drone ĐÃ vượt hoặc ngang gate: dùng linear plan thẳng tới gate (loop).
        plan = []
        use_tunnel = dn < -0.5
        if use_tunnel:
            approach = [gate[0] - 3.0, gate[1], gate[2]]
            exit_pt = [gate[0] + 3.0, gate[1], gate[2]]
            for k in range(self._N):
                alpha = (k + 1) / self._N
                if alpha < 0.25:
                    r = alpha / 0.25
                    px = x + r * (approach[0] - x)
                    py = y + r * (approach[1] - y)
                    pz = z + r * (approach[2] - z)
                elif alpha < 0.55:
                    r = (alpha - 0.25) / 0.30
                    px = approach[0] + r * (gate[0] - approach[0])
                    py = gate[1]
                    pz = gate[2]
                elif alpha < 0.85:
                    r = (alpha - 0.55) / 0.30
                    px = gate[0] + r * (exit_pt[0] - gate[0])
                    py = gate[1]
                    pz = gate[2]
                else:
                    r = (alpha - 0.85) / 0.15
                    px = exit_pt[0] + r * (goal[0] - exit_pt[0])
                    py = exit_pt[1] + r * (goal[1] - exit_pt[1])
                    pz = exit_pt[2] + r * (goal[2] - exit_pt[2])
                state_k = [px, py, pz, qw, qx, qy, qz, self.target_speed, 0.0, 0.0]
                plan += state_k + [gate[0], gate[1], gate[2]]
        else:
            # Linear plan: drone -> gate trực tiếp. Cho phép loop, đi backward, climb/dive.
            for k in range(self._N):
                alpha = (k + 1) / self._N
                px = x + alpha * (gate[0] - x)
                py = y + alpha * (gate[1] - y)
                pz = z + alpha * (gate[2] - z)
                state_k = [px, py, pz, qw, qx, qy, qz, self.target_speed, 0.0, 0.0]
                plan += state_k + [gate[0], gate[1], gate[2]]

        quad_sT = list(goal) + [1.0, 0.0, 0.0, 0.0] + [self.target_speed, 0.0, 0.0]
        ref_traj = quad_s0 + plan + quad_sT

        opt_u, x_pred = self.mpc.solve(ref_traj)

        self._next = [
            float(x_pred[self.lookahead, 0]),
            float(x_pred[self.lookahead, 1]),
            float(x_pred[self.lookahead, 2]),
        ]

        src = "VISION" if self._vision_gate is not None else "WAYPOINT"
        self.get_logger().info(
            f"GATE {self.current_idx}/{len(self.gates)} ({src}) "
            f"target=({gate[0]:.1f},{gate[1]:.1f},{gate[2]:.1f}) "
            f"CUR=({x:.2f},{y:.2f},{z:.2f}) NEXT=({self._next[0]:.2f},{self._next[1]:.2f},{self._next[2]:.2f})"
        )

    def vision_callback(self, msg: PoseStamped):
        """Camera nhìn thấy gate -> lưu lại để odom_callback dùng."""
        self._vision_gate = (
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            float(msg.pose.position.z),
        )

    def arm(self):
        msg = VehicleCommand()
        msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        msg.param1 = 1.0
        msg.param2 = 21196.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 255
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)
        self.get_logger().info("ARM sent (force)")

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
        self.get_logger().info("OFFBOARD mode")

    def land(self):
        msg = VehicleCommand()
        msg.command = VehicleCommand.VEHICLE_CMD_NAV_LAND
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)
        self.get_logger().info("LAND command sent")


def main(args=None):
    rclpy.init(args=args)
    node = MPCNodePX4Gate()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
