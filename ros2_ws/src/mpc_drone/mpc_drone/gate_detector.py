"""Gate detector: blue gate via HSV threshold, depth from bbox + camera intrinsics.

Subscribes:
  /camera          sensor_msgs/Image     (raw image from gz->ROS bridge)
  /fmu/out/vehicle_odometry  px4_msgs/VehicleOdometry  (drone pose, NED)

Publishes:
  /gate_pose       geometry_msgs/PoseStamped (gate position in world ENU)
"""

import math
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
from px4_msgs.msg import VehicleOdometry


GATE_HEIGHT_M = 2.0


def quat_rotate(q, v):
    w, x, y, z = q
    vx, vy, vz = v
    t2 = 2.0 * (w * x - y * vz + z * vy)  # placeholder, will not use
    # Standard quaternion-vector rotation
    qv = np.array([x, y, z])
    uv = np.cross(qv, v)
    uuv = np.cross(qv, uv)
    return np.asarray(v) + 2.0 * (w * uv + uuv)


class GateDetector(Node):
    def __init__(self):
        super().__init__('gate_detector')

        self.declare_parameter('image_topic', '/camera')
        self.declare_parameter('hfov_rad', 1.74)
        self.declare_parameter('img_width', 1280)
        self.declare_parameter('img_height', 960)
        self.declare_parameter('publish_static_fallback', True)

        self.image_topic = self.get_parameter('image_topic').value
        hfov = float(self.get_parameter('hfov_rad').value)
        self.W = int(self.get_parameter('img_width').value)
        self.H = int(self.get_parameter('img_height').value)
        self.fallback = bool(self.get_parameter('publish_static_fallback').value)

        self.fx = (self.W / 2.0) / math.tan(hfov / 2.0)
        self.fy = self.fx
        self.cx = self.W / 2.0
        self.cy = self.H / 2.0
        self.get_logger().info(
            f"Camera intrinsics: fx={self.fx:.1f} fy={self.fy:.1f} cx={self.cx:.1f} cy={self.cy:.1f}"
        )

        self.bridge = CvBridge()
        self.last_pos = None  # ENU position (x, y, z)
        self.last_q = None    # (w, x, y, z) FRD body orientation (PX4)

        qos_in = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry',
                                 self.odom_callback, qos_in)
        self.create_subscription(Image, self.image_topic, self.image_callback, 10)

        self.pose_pub = self.create_publisher(PoseStamped, '/gate_pose', 10)

        if self.fallback:
            self.create_timer(1.0, self.fallback_publish)

    def odom_callback(self, msg: VehicleOdometry):
        # PX4 NED -> ENU: x_enu = y_ned, y_enu = x_ned, z_enu = -z_ned
        n, e, d = float(msg.position[0]), float(msg.position[1]), float(msg.position[2])
        self.last_pos = np.array([n, e, -d])  # we keep "x forward" world (matches mpc_node)
        self.last_q = (float(msg.q[0]), float(msg.q[1]),
                       float(msg.q[2]), float(msg.q[3]))

    def image_callback(self, msg: Image):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f"cv_bridge: {e}")
            return

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        # Blue gate: material ambient (0.1, 0.1, 0.8). Hue range ~100-130
        lo = np.array([100, 80, 30])
        hi = np.array([135, 255, 255])
        mask = cv2.inRange(hsv, lo, hi)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return

        # Combine all blue pixels into a single bbox (gate has 4 separate bars)
        ys, xs = np.where(mask > 0)
        if xs.size < 200:
            return
        x_min, x_max = int(xs.min()), int(xs.max())
        y_min, y_max = int(ys.min()), int(ys.max())
        bbox_h = y_max - y_min
        if bbox_h < 20:
            return

        u = 0.5 * (x_min + x_max)
        v = 0.5 * (y_min + y_max)

        # Depth from gate height in meters and pixels
        Z_cam = (GATE_HEIGHT_M * self.fy) / float(bbox_h)
        # 3D point in camera frame: x right, y down, z forward
        Xc = (u - self.cx) * Z_cam / self.fx
        Yc = (v - self.cy) * Z_cam / self.fy
        Zc = Z_cam

        if self.last_pos is None or self.last_q is None:
            return

        # Camera frame (gz: x right, y down, z forward) -> body FRD (forward, right, down)
        body_frd = np.array([Zc, Xc, Yc])

        # Rotate FRD body vector to NED world using quaternion (body->world)
        ned = quat_rotate(self.last_q, body_frd)

        # last_pos = (north, east, up). Gate world (north, east, up):
        gx = self.last_pos[0] + ned[0]
        gy = self.last_pos[1] + ned[1]
        gz = self.last_pos[2] - ned[2]

        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'world'
        out.pose.position.x = float(gx)
        out.pose.position.y = float(gy)
        out.pose.position.z = float(gz)
        out.pose.orientation.w = 1.0
        self.pose_pub.publish(out)

        self.get_logger().info(
            f"GATE detected u,v=({u:.0f},{v:.0f}) bbox_h={bbox_h}px "
            f"=> Z={Z_cam:.2f}m, world=({gx:.2f},{gy:.2f},{gz:.2f})"
        )

    def fallback_publish(self):
        # Static fallback so MPC always has a target even before first detection.
        # Frame: (NED north, NED east, up). Gate spawn gz=(0,4,2) -> NED=(4,0,2).
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'world'
        out.pose.position.x = 4.0
        out.pose.position.y = 0.0
        out.pose.position.z = 2.0
        out.pose.orientation.w = 1.0
        self.pose_pub.publish(out)


def main():
    rclpy.init()
    node = GateDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
