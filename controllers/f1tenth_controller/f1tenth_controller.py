#!/usr/bin/env python3
"""
Passive Subscriber F1TENTH Controller for BMW X5 in Webots R2025a.

Design:
- Zero automatic movement on startup: vehicle stays parked with brakes locked.
- Zero internal AI, FSM, or manual keyboard/gamepad processing.
- Purely listens as a subscriber to TWO topics only:
    1. /controller (ackermann_msgs/msg/AckermannDriveStamped) -> vehicle drive actuation
    2. /vision     (std_msgs/msg/String, JSON)                -> passive vision state/status
- Publishes raw sensor streams (/scan, /odom, /camera/image_raw) via external ROS 2 bridge
  (when F1TENTH_USE_EXTERNAL_BRIDGE=1) or built-in ROS 2 node otherwise.
- Renders a clean 260x150 On-Screen Mini-Map HUD showing vehicle position and topic status.
"""

import sys
import os
import math
import time
import socket
import struct
import json

try:
    import numpy as np
    NUMPY_AVAILABLE = True
except ImportError:
    NUMPY_AVAILABLE = False

try:
    from vehicle import Driver
    from controller import Display
except Exception:
    Driver = None
    Display = None

# Local and system ROS 2 paths
for ros_pkg_dir in [
    '/opt/ros/jazzy/lib/python3.12/site-packages',
    '/home/amir/F1-10/sim_2d/install/f1tenth_gym_ros/lib/python3.12/site-packages'
]:
    if os.path.exists(ros_pkg_dir) and ros_pkg_dir not in sys.path:
        sys.path.append(ros_pkg_dir)

# ROS 2 Jazzy integration (used only when external bridge is not active)
try:
    import rclpy
    from std_msgs.msg import String
    from sensor_msgs.msg import LaserScan, Image
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster
    from ackermann_msgs.msg import AckermannDriveStamped
    ROS2_AVAILABLE = True
    ROS2_IMPORT_ERROR = None
except Exception as _err:
    ROS2_AVAILABLE = False
    ROS2_IMPORT_ERROR = str(_err)

MAX_LIDAR_RANGE = 30.0        # meters
MIN_LIDAR_VALID = 0.05        # meters (filter vehicle hood / bumper self-hits <= 0.05m)
MAX_SPEED_MPS = 30.0          # 108 km/h (responsive full-scale F1TENTH racing speed)
MIN_SPEED_MPS = -10.0         # -36.0 km/h (reverse speed)
MAX_STEER_RAD = 0.4189        # ~24 degrees (F1TENTH steering limit)
CMD_WATCHDOG_SEC = 1.0        # Lock brakes if no /controller command within 1.0s
VISION_WATCHDOG_SEC = 2.0     # HUD indicator timeout for /vision


def sanitize_and_process_lidar(raw_ranges, max_range=MAX_LIDAR_RANGE):
    """
    Sanitizes raw LiDAR range array:
    Replaces None, NaN, inf, > max_range, or values <= 0.05m with max_range.
    """
    clean = []
    for r in raw_ranges:
        if r is None or math.isnan(r) or math.isinf(r) or r > max_range or r <= MIN_LIDAR_VALID:
            clean.append(max_range)
        else:
            clean.append(float(r))
    return clean


class MiniMapOverlay:
    """
    Real-Time On-Screen Mini-Map HUD (260x150) rendered directly on Webots Display.
    Displays track outline, vehicle position/heading, speed, and subscriber status.
    """
    def __init__(self, display):
        self.display = display
        self.width = display.getWidth()
        self.height = display.getHeight()

        self.min_x = -233.0
        self.min_y = -76.0
        self.scale = 0.330
        self.off_x = 42
        self.off_y = 24
        self.scaled_h = 119

        self.track_pts = [
            (0.00, 0.00), (12.87, 0.30), (25.82, 0.31), (38.77, 0.15), (51.72, -0.02),
            (64.67, -0.12), (77.62, -0.14), (90.57, -0.08), (103.51, 0.04), (116.46, 0.18),
            (129.41, 0.25), (142.36, 0.17), (155.30, -0.17), (168.24, -0.68), (181.19, -1.08),
            (194.13, -1.05), (207.06, -0.30), (219.89, 1.44), (232.50, 4.34), (244.73, 8.57),
            (256.35, 14.27), (267.02, 21.58), (276.44, 30.44), (284.38, 40.66), (290.59, 52.00),
            (294.81, 64.23), (296.82, 77.00), (296.66, 89.94), (294.41, 102.68), (290.07, 114.86),
            (283.62, 126.07), (275.51, 136.15), (266.32, 145.27), (256.53, 153.74), (246.39, 161.79),
            (235.60, 168.94), (223.74, 174.05), (210.92, 175.13), (198.73, 171.00), (188.47, 163.18),
            (181.07, 152.63), (177.97, 140.12), (176.73, 127.23), (172.78, 114.97), (165.01, 104.67),
            (154.48, 97.25), (141.88, 95.25), (130.17, 100.52), (120.48, 109.08), (111.77, 118.66),
            (103.48, 128.61), (95.66, 138.93), (88.37, 149.63), (81.62, 160.68), (75.24, 171.94),
            (68.88, 183.22), (62.22, 194.33), (54.96, 205.05), (46.89, 215.17), (38.08, 224.66),
            (28.68, 233.56), (18.82, 241.95), (8.60, 249.90), (-1.98, 257.36), (-12.96, 264.22),
            (-24.39, 270.32), (-36.25, 275.49), (-48.53, 279.60), (-61.12, 282.59), (-73.94, 284.41),
            (-86.87, 285.01), (-99.79, 284.35), (-112.58, 282.36), (-125.07, 278.95), (-137.04, 274.03),
            (-148.29, 267.64), (-158.78, 260.05), (-168.56, 251.57), (-177.73, 242.43), (-186.39, 232.81),
            (-194.56, 222.76), (-202.17, 212.29), (-209.17, 201.40), (-215.51, 190.11), (-221.07, 178.42),
            (-225.69, 166.33), (-229.19, 153.86), (-231.37, 141.11), (-232.27, 128.19), (-232.07, 115.25),
            (-230.97, 102.35), (-229.13, 89.53), (-226.64, 76.83), (-223.46, 64.28), (-219.57, 51.93),
            (-214.93, 39.84), (-209.57, 28.05), (-203.62, 16.56), (-197.24, 5.28), (-190.60, -5.83),
            (-183.85, -16.88), (-176.98, -27.86), (-169.68, -38.55), (-161.60, -48.67), (-152.49, -57.86),
            (-142.24, -65.74), (-130.80, -71.76), (-118.29, -74.97), (-105.42, -74.24), (-93.37, -69.63),
            (-83.02, -61.92), (-75.58, -51.40), (-72.68, -38.85), (-71.92, -25.92), (-69.41, -13.26),
            (-62.72, -2.29), (-51.26, 3.20), (-38.36, 2.80), (-25.58, 0.72), (-12.69, -0.36)
        ]
        self.px_pts = [self.to_px(p[0], p[1]) for p in self.track_pts]

        try:
            self.display.setOpacity(0.90)
        except Exception:
            pass

        self.render_static_background()
        self.bg_image = self.display.imageCopy(0, 0, self.width, self.height)

    def to_px(self, wx, wy):
        px = int(self.off_x + (wx - self.min_x) * self.scale)
        py = int(self.off_y + self.scaled_h - (wy - self.min_y) * self.scale)
        return max(2, min(self.width - 3, px)), max(22, min(self.height - 3, py))

    def render_static_background(self):
        self.display.setColor(0x0A0F1D)
        self.display.setAlpha(0.88)
        self.display.fillRectangle(0, 0, self.width, self.height)

        self.display.setColor(0x1E293B)
        self.display.setAlpha(1.0)
        self.display.drawRectangle(0, 0, self.width, self.height)

        self.display.setColor(0x050914)
        self.display.fillRectangle(1, 1, self.width - 2, 20)
        self.display.setColor(0x1E293B)
        self.display.drawLine(1, 21, self.width - 2, 21)

        self.display.setColor(0x334155)
        n = len(self.px_pts)
        for i in range(n - 1):
            p1 = self.px_pts[i]
            p2 = self.px_pts[i + 1]
            self.display.drawLine(p1[0], p1[1] - 1, p2[0], p2[1] - 1)
            self.display.drawLine(p1[0], p1[1] + 1, p2[0], p2[1] + 1)
        self.display.drawLine(self.px_pts[-1][0], self.px_pts[-1][1] - 1, self.px_pts[0][0], self.px_pts[0][1] - 1)
        self.display.drawLine(self.px_pts[-1][0], self.px_pts[-1][1] + 1, self.px_pts[0][0], self.px_pts[0][1] + 1)

        self.display.setColor(0x38BDF8)
        for i in range(n - 1):
            p1 = self.px_pts[i]
            p2 = self.px_pts[i + 1]
            self.display.drawLine(p1[0], p1[1], p2[0], p2[1])
        self.display.drawLine(self.px_pts[-1][0], self.px_pts[-1][1], self.px_pts[0][0], self.px_pts[0][1])

        s_px = self.to_px(22.0, 0.0)
        self.display.setColor(0xFFD700)
        self.display.drawLine(s_px[0], s_px[1] - 5, s_px[0], s_px[1] + 5)
        self.display.setColor(0xFFFFFF)
        self.display.drawLine(s_px[0] + 1, s_px[1] - 3, s_px[0] + 1, s_px[1] + 3)

    def update(self, car_x, car_y, car_yaw, ctrl_active, vision_active, speed_kmh):
        self.display.imagePaste(self.bg_image, 0, 0, False)

        self.display.setFont("Arial", 10, True)
        self.display.setColor(0x00D2FF)
        self.display.drawText("ARAK-UT", 6, 4)

        if ctrl_active:
            mode_col = 0x10B981
            mode_label = "ACTIVE"
        else:
            mode_col = 0xF59E0B
            mode_label = "WAITING"

        self.display.setColor(mode_col)
        self.display.drawText(mode_label, 86, 4)

        self.display.setColor(0xFFFFFF)
        if speed_kmh < -0.5:
            spd_str = f"R {abs(int(round(speed_kmh))):2d} km/h"
        else:
            spd_str = f"{abs(int(round(speed_kmh))):2d} km/h"
        self.display.drawText(spd_str, self.width - 64, 4)

        cx, cy = self.to_px(car_x, car_y)
        car_col = 0x00FF88 if ctrl_active else 0xF59E0B
        self.display.setColor(car_col)
        self.display.fillOval(cx, cy, 3, 3)

        hx = int(cx + 7 * math.cos(car_yaw))
        hy = int(cy - 7 * math.sin(car_yaw))
        self.display.setColor(0xFFFFFF)
        self.display.drawLine(cx, cy, hx, hy)

        self.display.setFont("Arial", 8, False)
        self.display.setColor(0x10B981 if ctrl_active else 0x94A3B8)
        self.display.drawText("CTRL: RX" if ctrl_active else "CTRL: WAIT", 6, self.height - 10)

        self.display.setColor(0xA855F7 if vision_active else 0x94A3B8)
        self.display.drawText("VIS: RX" if vision_active else "VIS: WAIT", self.width - 62, self.height - 10)


class RosBridgeNode:
    """
    Fallback internal ROS 2 Jazzy bridge (used only if external ros2_f1tenth_bridge.py is disabled).
    Subscribes to /controller & /vision; publishes /scan, /odom & /camera/image_raw.
    """
    def __init__(self):
        self.node = rclpy.create_node('f1tenth_simulator_bridge')
        self.scan_pub = self.node.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.node.create_publisher(Odometry, '/odom', 10)
        self.camera_pub = self.node.create_publisher(Image, '/camera/image_raw', 10)
        self.tf_broadcaster = TransformBroadcaster(self.node)

        self.controller_sub = self.node.create_subscription(
            AckermannDriveStamped,
            '/controller',
            self.controller_callback,
            10
        )
        self.vision_sub = self.node.create_subscription(
            String,
            '/vision',
            self.vision_callback,
            10
        )

        self.cmd_speed = 0.0
        self.cmd_steer = 0.0
        self.last_ctrl_time = 0.0
        self.has_ctrl_command = False

        self.latest_vision_data = None
        self.last_vision_time = 0.0
        self._tx_warned = False

    def controller_callback(self, msg):
        self.cmd_speed = float(msg.drive.speed) * 3.6
        self.cmd_steer = float(msg.drive.steering_angle)
        self.last_ctrl_time = time.time()
        self.has_ctrl_command = True

    def vision_callback(self, msg):
        self.latest_vision_data = msg.data
        self.last_vision_time = time.time()

    def publish_scan(self, raw_ranges, fov, stamp=None):
        msg = LaserScan()
        msg.header.stamp = stamp if stamp is not None else self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'bmw_x3/base_link'
        msg.angle_min = -fov / 2.0
        msg.angle_max = fov / 2.0
        msg.angle_increment = fov / max(len(raw_ranges) - 1, 1)
        msg.time_increment = 0.0
        msg.scan_time = 0.08
        msg.range_min = 0.2
        msg.range_max = MAX_LIDAR_RANGE
        # Webots Lidar rays scan Left -> Right (+fov/2 -> -fov/2); reverse to CCW for ROS 2
        msg.ranges = [
            float(r) if (r is not None and not math.isnan(r) and not math.isinf(r)) else MAX_LIDAR_RANGE
            for r in reversed(raw_ranges)
        ]
        self.scan_pub.publish(msg)

    def publish_odom(self, x, y, yaw, speed_kmh, stamp=None):
        now_msg = stamp if stamp is not None else self.node.get_clock().now().to_msg()
        qz = math.sin(float(yaw) / 2.0)
        qw = math.cos(float(yaw) / 2.0)

        msg = Odometry()
        msg.header.stamp = now_msg
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'bmw_x3/base_link'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = float(speed_kmh / 3.6)
        self.odom_pub.publish(msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = now_msg
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'bmw_x3/base_link'
        tf_msg.transform.translation.x = float(x)
        tf_msg.transform.translation.y = float(y)
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = 0.0
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

    def publish_camera_frame(self, width, height, bgra_bytes):
        if not NUMPY_AVAILABLE:
            return
        expected = width * height * 4
        if len(bgra_bytes) != expected:
            return
        frame = np.frombuffer(bgra_bytes, dtype=np.uint8).reshape((height, width, 4))
        bgr_bytes = frame[:, :, :3].tobytes()

        msg = Image()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'bmw_x3/camera_link'
        msg.height = int(height)
        msg.width = int(width)
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = int(width) * 3
        msg.data = bgr_bytes
        self.camera_pub.publish(msg)

    def spin_once(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)


class SocketBridge:
    """
    Zero-dependency IPC bridge to external ros2_f1tenth_bridge.py:
    - UDP 127.0.0.1:9090 <- receives {"type": "controller", ...} and {"type": "vision", ...}
    - UDP 127.0.0.1:9091 -> sends {"x", "y", "speed", "yaw", "scan"}
    - TCP 127.0.0.1:9092 -> sends raw camera frames (!III + BGRA bytes)
    """
    def __init__(self, in_port=9090, out_port=9091, cam_port=9092):
        self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except Exception:
            pass
        self.rx_sock.setblocking(False)
        try:
            self.rx_sock.bind(('127.0.0.1', in_port))
        except Exception:
            pass

        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.out_addr = ('127.0.0.1', out_port)

        self.cam_addr = ('127.0.0.1', cam_port)
        self.cam_sock = None
        self.last_cam_connect_attempt = 0.0

        self.cmd_speed = 0.0
        self.cmd_steer = 0.0
        self.last_ctrl_time = 0.0
        self.has_ctrl_command = False

        self.latest_vision_data = None
        self.last_vision_time = 0.0
        self._tx_warned = False

    def poll_commands(self):
        try:
            while True:
                data, _ = self.rx_sock.recvfrom(8192)
                msg = json.loads(data.decode('utf-8'))
                msg_type = msg.get('type')
                if msg_type == 'vision':
                    self.latest_vision_data = msg.get('data')
                    self.last_vision_time = time.time()
                elif msg_type == 'controller' or ('speed' in msg and 'steer' in msg):
                    self.cmd_speed = float(msg['speed'])
                    self.cmd_steer = float(msg['steer'])
                    self.last_ctrl_time = time.time()
                    self.has_ctrl_command = True
        except (BlockingIOError, socket.error):
            pass
        except Exception:
            pass

    def send_telemetry(self, x, y, speed_kmh, yaw, ranges, fov=None):
        try:
            sub_ranges = [round(float(r), 2) for r in ranges]
            payload_dict = {
                'x': round(x, 2),
                'y': round(y, 2),
                'speed': round(speed_kmh, 1),
                'yaw': round(yaw, 3),
                'scan': sub_ranges
            }
            if fov is not None:
                payload_dict['fov'] = round(float(fov), 6)
            payload = json.dumps(payload_dict).encode('utf-8')
            self.tx_sock.sendto(payload, self.out_addr)
        except Exception as e:
            if not self._tx_warned:
                print(f"[IPC WARNING] Failed to send telemetry UDP packet: {e}", flush=True)
                self._tx_warned = True

    def send_camera_frame(self, width, height, bgra_bytes):
        now = time.time()
        if self.cam_sock is None:
            if (now - self.last_cam_connect_attempt) < 1.0:
                return
            self.last_cam_connect_attempt = now
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(0.05)
                sock.connect(self.cam_addr)
                sock.settimeout(0.2)
                self.cam_sock = sock
            except Exception:
                return

        try:
            header = struct.pack('!III', int(width), int(height), len(bgra_bytes))
            self.cam_sock.sendall(header + bgra_bytes)
        except Exception:
            try:
                self.cam_sock.close()
            except Exception:
                pass
            self.cam_sock = None


def main():
    print(f"[PYTHON INFO] exe={sys.executable}, version={sys.version.split()[0]}", flush=True)

    driver = Driver()
    time_step = int(driver.getBasicTimeStep())
    if time_step <= 0:
        time_step = 10

    lidar = driver.getDevice("lidar") or driver.getDevice("Velodyne Puck") or driver.getDevice("Velodyne VLP-16")
    if lidar:
        lidar.enable(time_step)
    else:
        sys.exit(1)

    camera = (
        driver.getDevice("camera rgb")
        or driver.getDevice("Astra rgb")
        or driver.getDevice("camera")
        or driver.getDevice("Camera")
    )
    if camera:
        camera.enable(time_step)

    gps = driver.getDevice("gps") or driver.getDevice("GPS")
    if gps:
        gps.enable(time_step)

    inertial_unit = driver.getDevice("inertial_unit") or driver.getDevice("InertialUnit")
    if inertial_unit:
        inertial_unit.enable(time_step)

    minimap_display = driver.getDevice("minimap")
    minimap_hud = MiniMapOverlay(minimap_display) if minimap_display else None

    use_external_bridge = os.environ.get("F1TENTH_USE_EXTERNAL_BRIDGE", "0") == "1"
    ros_bridge = None
    socket_bridge = None

    if not use_external_bridge and ROS2_AVAILABLE:
        try:
            rclpy.init()
            ros_bridge = RosBridgeNode()
            print("📡 [INTERNAL ROS 2] Active: Subscribers [/controller, /vision] | Publishers [/scan, /odom, /camera/image_raw]", flush=True)
        except Exception as e:
            print(f"[ROS 2 EXCEPTION] Failed to initialize internal ROS 2 node: {e}", flush=True)

    if ros_bridge is None:
        socket_bridge = SocketBridge()
        print("📡 [IPC BRIDGE] Forwarding sensors to external ros2_f1tenth_bridge.py", flush=True)

    # Start parked with brakes locked
    driver.setGear(1)
    driver.setBrakeIntensity(1.0)
    driver.setCruisingSpeed(0.0)
    driver.setSteeringAngle(0.0)
    driver.step()

    print("🚗 [PASSIVE SUBSCRIBER READY] Vehicle parked. Waiting for /controller and /vision...", flush=True)

    tick_count = 0
    while driver.step() != -1:
        tick_count += 1
        now = time.time()

        car_x, car_y = 0.0, 0.0
        if gps:
            vals = gps.getValues()
            if vals and len(vals) >= 2 and not math.isnan(vals[0]):
                car_x, car_y = vals[0], vals[1]

        car_yaw = 0.0
        if inertial_unit:
            rpy = inertial_unit.getRollPitchYaw()
            if rpy and len(rpy) >= 3 and not math.isnan(rpy[2]):
                car_yaw = rpy[2]

        raw_speed_kmh = driver.getCurrentSpeed()
        current_speed_kmh = 0.0 if (math.isnan(raw_speed_kmh) or math.isinf(raw_speed_kmh)) else float(raw_speed_kmh)

        try:
            num_layers = lidar.getNumberOfLayers()
        except Exception:
            num_layers = 1

        if num_layers > 1:
            raw_lidar = lidar.getLayerRangeImage(num_layers // 2) or []
        else:
            raw_lidar = lidar.getRangeImage() or []
        sanitized_ranges = sanitize_and_process_lidar(raw_lidar)
        if len(sanitized_ranges) > 720:
            stride = max(1, len(sanitized_ranges) // 720)
            sanitized_ranges = sanitized_ranges[::stride]
        lidar_fov = lidar.getFov()

        # Poll incoming /controller & /vision commands and publish raw sensors
        if ros_bridge:
            ros_bridge.spin_once()
            if tick_count % 2 == 0:
                now_msg = ros_bridge.node.get_clock().now().to_msg()
                ros_bridge.publish_odom(car_x, car_y, car_yaw, current_speed_kmh, stamp=now_msg)
                if tick_count % 8 == 0:
                    ros_bridge.publish_scan(sanitized_ranges, lidar_fov, stamp=now_msg)
            if camera and tick_count % 10 == 0:
                img_data = camera.getImage()
                if img_data:
                    ros_bridge.publish_camera_frame(camera.getWidth(), camera.getHeight(), img_data)

            ctrl_active = ros_bridge.has_ctrl_command and (now - ros_bridge.last_ctrl_time) < CMD_WATCHDOG_SEC
            vision_active = (now - ros_bridge.last_vision_time) < VISION_WATCHDOG_SEC
            cmd_spd = ros_bridge.cmd_speed
            cmd_str = ros_bridge.cmd_steer
        else:
            socket_bridge.poll_commands()
            if tick_count % 2 == 0:
                socket_bridge.send_telemetry(car_x, car_y, current_speed_kmh, car_yaw, sanitized_ranges, lidar_fov)
            if camera and tick_count % 10 == 0:
                img_data = camera.getImage()
                if img_data:
                    socket_bridge.send_camera_frame(camera.getWidth(), camera.getHeight(), img_data)

            ctrl_active = socket_bridge.has_ctrl_command and (now - socket_bridge.last_ctrl_time) < CMD_WATCHDOG_SEC
            vision_active = (now - socket_bridge.last_vision_time) < VISION_WATCHDOG_SEC
            cmd_spd = socket_bridge.cmd_speed
            cmd_str = socket_bridge.cmd_steer

        # Pure passive actuation: only move when receiving /controller commands
        if ctrl_active:
            target_speed = max(MIN_SPEED_MPS * 3.6, min(MAX_SPEED_MPS * 3.6, cmd_spd))
            steer = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, cmd_str))
            driver.setGear(-1 if target_speed < -0.5 else 1)
            driver.setBrakeIntensity(0.0)
            driver.setCruisingSpeed(target_speed)
            driver.setSteeringAngle(-steer)
        else:
            driver.setGear(1)
            driver.setBrakeIntensity(1.0)
            driver.setCruisingSpeed(0.0)
            driver.setSteeringAngle(0.0)

        if minimap_hud and tick_count % 4 == 0:
            minimap_hud.update(car_x, car_y, car_yaw, ctrl_active, vision_active, current_speed_kmh)


if __name__ == "__main__":
    main()
