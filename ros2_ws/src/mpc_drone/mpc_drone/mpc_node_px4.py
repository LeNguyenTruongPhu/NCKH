from mpc_drone.high_mpc_locator import ensure_high_mpc_on_path, high_mpc_so_path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleOdometry, OffboardControlMode, VehicleCommand, VehicleRatesSetpoint

high_mpc_root = ensure_high_mpc_on_path()
from high_mpc.mpc.high_mpc import High_MPC  # noqa: E402
from high_mpc.common.quad_index import *  # noqa: E402,F403

class MPCNodePX4(Node):
    def __init__(self):
        super().__init__('mpc_node_px4')

        # Khởi tạo bộ giải MPC từ file .so đã biên dịch
        so_path = high_mpc_so_path(high_mpc_root)
        self.plan_T = 2.0   # Tầm nhìn dự đoán 2 giây
        self.plan_dt = 0.04 # Chu kỳ tính toán
        self._N = int(self.plan_T / self.plan_dt) # Số bước dự đoán (50 bước)
        self.mpc = High_MPC(T=self.plan_T, dt=self.plan_dt, so_path=so_path)

        # Tọa độ: Đích cuối (6.0) và Cổng (3.0)
        self.goal_pos = np.array([5.0, 0.0, 2.0]) 
        self.gate_pos = np.array([2.0, 0.0, 2.0]) 

        # Cấu hình giao tiếp ROS 2 với PX4
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.odom_sub = self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.odom_callback, qos)
        self.rates_pub = self.create_publisher(VehicleRatesSetpoint, '/fmu/in/vehicle_rates_setpoint', qos)
        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.cmd_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)

        self.timer = self.create_timer(self.plan_dt, self.control_loop)
        self.current_state = None
        self.counter = 0

    def odom_callback(self, msg):
        # Lưu trạng thái drone (Chuyển NED của PX4 sang ENU: Z hướng lên)
        state = np.zeros(10)
        state[kPosX], state[kPosY], state[kPosZ] = msg.position[0], msg.position[1], -msg.position[2]
        state[kQuatW:kQuatZ+1] = msg.q
        state[kVelX], state[kVelY], state[kVelZ] = msg.velocity[0], msg.velocity[1], -msg.velocity[2]
        self.current_state = state

    def control_loop(self):
        self.publish_offboard_control_mode() # Luôn gửi tâm nhịp offboard

        # Tự động Arm và chuyển mode Offboard sau một khoảng thời gian
        if self.counter == 50: self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        if self.counter == 70: self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        self.counter += 1

        if self.current_state is None or self.counter < 100: return

        # 1. KIỂM TRA ĐÃ ĐẾN ĐÍCH CHƯA
        dist_to_goal = np.linalg.norm(self.current_state[kPosX:kPosZ+1] - self.goal_pos)
        if dist_to_goal < 0.2: # Nếu cách đích < 20cm thì đứng yên
            self.publish_rates_setpoint(np.array([9.81, 0, 0, 0])) # Gửi gia tốc trọng trường để treo mình
            return

        # 2. LOGIC ÉP BAY QUA CỔNG
        P = list(self.current_state) # Bắt đầu vector tham số bằng trạng thái hiện tại
        
        # Chỉ khi vượt qua cổng (X > 3.1) mới cho phép MPC nhìn về đích cuối
        is_passed = self.current_state[kPosX] > (self.gate_pos[0] + 1.1)
        target = self.goal_pos if is_passed else self.gate_pos
        # Tăng trọng số lên 25.0 (rất cao) để drone bám sát tâm cổng, không dám né
        weight = 15.0 if is_passed else 25.0 

        for i in range(self._N):
            s_ref = np.zeros(10)
            s_ref[kPosX:kPosZ+1] = target # Gán tọa độ mục tiêu
            s_ref[kQuatW] = 1.0           # Giữ hướng thẳng
            time_info = [float(i * self.plan_dt), 1.0, weight] 
            P += list(s_ref) + time_info  # Đóng gói vào vector P

        s_goal = np.zeros(10) # Mục tiêu cuối cùng của bộ giải
        s_goal[kPosX:kPosZ+1] = self.goal_pos
        s_goal[kQuatW] = 1.0
        P += list(s_goal)

        # 3. GIẢI MPC VÀ GỬI LỆNH
        opt_u, _ = self.mpc.solve(np.array(P))
        self.publish_rates_setpoint(opt_u)

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.body_rate = True # Bật chế độ điều khiển tốc độ góc
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

    def publish_rates_setpoint(self, opt_u):
        msg = VehicleRatesSetpoint()
        # Lấy tốc độ góc Roll, Pitch, Yaw từ kết quả tối ưu của MPC
        msg.roll, msg.pitch, msg.yaw = float(opt_u[kWx]), float(opt_u[kWy]), float(opt_u[kWz])
        
        # Tính toán lực đẩy dựa trên hover_thrust (0.58 giúp bù độ cao khi nghiêng)
        hover_thrust = 0.58 
        norm_thrust = (float(opt_u[kThrust]) / 9.81) * hover_thrust
        msg.thrust_body = [0.0, 0.0, -max(0.1, min(0.8, norm_thrust))] # Dấu âm cho hệ NED
        
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.rates_pub.publish(msg)

    def publish_vehicle_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand(command=command, param1=p1, param2=p2, target_system=1, target_component=1, source_system=1, source_component=1, from_external=True)
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MPCNodePX4()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
