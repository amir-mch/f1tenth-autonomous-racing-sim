#!/usr/bin/env python3
"""
ROS 2 Jazzy Passive Bridge Node for F1TENTH Simulator.

Subscribers (2 only):
  - /controller (ackermann_msgs/msg/AckermannDriveStamped)
  - /vision     (std_msgs/msg/String, JSON)

Publishers (raw sensor streams):
  - /scan             (sensor_msgs/msg/LaserScan)
  - /odom             (nav_msgs/msg/Odometry)
  - /camera/image_raw (sensor_msgs/msg/Image, bgr8)
"""

import json
import math
import socket
import struct
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan, Image
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from ackermann_msgs.msg import AckermannDriveStamped


class F1TenthRos2Bridge(Node):
    def __init__(self):
        super().__init__('f1tenth_simulator_bridge')

        # 3 Raw Sensor Publishers + TF Broadcasters
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.camera_pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        cam_tf = TransformStamped()
        cam_tf.header.stamp = self.get_clock().now().to_msg()
        cam_tf.header.frame_id = 'bmw_x3/base_link'
        cam_tf.child_frame_id = 'bmw_x3/camera_link'
        cam_tf.transform.translation.x = 1.72
        cam_tf.transform.translation.y = 0.0
        cam_tf.transform.translation.z = 1.40
        cam_tf.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(cam_tf)

        # Exactly 2 Subscribers: /controller and /vision
        self.controller_sub = self.create_subscription(
            AckermannDriveStamped,
            '/controller',
            self.controller_callback,
            10
        )
        self.vision_sub = self.create_subscription(
            String,
            '/vision',
            self.vision_callback,
            10
        )

        # UDP Sockets to Webots controller
        self.webots_cmd_addr = ('127.0.0.1', 9090)
        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.cmd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except Exception:
            pass

        self.telemetry_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.telemetry_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except Exception:
            pass
        self.telemetry_sock.setblocking(False)
        try:
            self.telemetry_sock.bind(('127.0.0.1', 9091))
        except Exception as e:
            self.get_logger().warn(f'Could not bind telemetry socket: {e}')

        # 50 Hz timer to poll LiDAR & Odometry telemetry from Webots
        self._telemetry_tick = 0
        self.timer = self.create_timer(0.02, self.poll_telemetry)

        # Background TCP server for raw camera frames (127.0.0.1:9092)
        self._stop_event = threading.Event()
        self._cam_thread = threading.Thread(target=self._camera_tcp_server, daemon=True)
        self._cam_thread.start()

        self.get_logger().info(
            'F1TENTH Simulator Bridge online | Subscribers: [/controller, /vision] | '
            'Publishers: [/scan, /odom, /camera/image_raw]'
        )

    def controller_callback(self, msg: AckermannDriveStamped):
        speed_kmh = float(msg.drive.speed) * 3.6
        steer_rad = float(msg.drive.steering_angle)
        payload = json.dumps({
            'type': 'controller',
            'speed': speed_kmh,
            'steer': steer_rad
        }).encode('utf-8')
        try:
            self.cmd_sock.sendto(payload, self.webots_cmd_addr)
        except Exception:
            pass

    def vision_callback(self, msg: String):
        payload = json.dumps({
            'type': 'vision',
            'data': msg.data
        }).encode('utf-8')
        try:
            self.cmd_sock.sendto(payload, self.webots_cmd_addr)
        except Exception:
            pass

    def poll_telemetry(self):
        latest_msg = None
        try:
            while True:
                data, _ = self.telemetry_sock.recvfrom(65536)
                latest_msg = json.loads(data.decode('utf-8'))
        except (BlockingIOError, socket.error):
            pass
        except Exception:
            pass

        if latest_msg is None:
            return

        self._telemetry_tick += 1
        now_msg = self.get_clock().now().to_msg()
        self.publish_odom(
            latest_msg.get('x', 0.0),
            latest_msg.get('y', 0.0),
            latest_msg.get('yaw', 0.0),
            latest_msg.get('speed', 0.0),
            stamp=now_msg,
        )
        scan = latest_msg.get('scan', [])
        if scan and (self._telemetry_tick % 4 == 0):
            self.publish_scan(scan, latest_msg.get('fov'), stamp=now_msg)

    def _recv_exact(self, conn, nbytes):
        buf = bytearray()
        while len(buf) < nbytes and not self._stop_event.is_set():
            chunk = conn.recv(nbytes - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf) if len(buf) == nbytes else None

    def _camera_tcp_server(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind(('127.0.0.1', 9092))
            srv.listen(2)
            srv.settimeout(0.5)
        except Exception as e:
            self.get_logger().warn(f'Could not bind camera TCP server: {e}')
            return

        while not self._stop_event.is_set():
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            except Exception:
                break

            with conn:
                conn.settimeout(2.0)
                while not self._stop_event.is_set():
                    try:
                        hdr = self._recv_exact(conn, 12)
                        if not hdr:
                            break
                        width, height, payload_len = struct.unpack('!III', hdr)
                        if payload_len == 0 or payload_len > 16 * 1024 * 1024:
                            break
                        raw = self._recv_exact(conn, payload_len)
                        if not raw:
                            break
                        self.publish_camera_frame(width, height, raw)
                    except socket.timeout:
                        continue
                    except Exception:
                        break
        try:
            srv.close()
        except Exception:
            pass

    def publish_camera_frame(self, width, height, bgra_bytes):
        expected = width * height * 4
        if len(bgra_bytes) != expected:
            return
        frame = np.frombuffer(bgra_bytes, dtype=np.uint8).reshape((height, width, 4))
        bgr_bytes = frame[:, :, :3].tobytes()

        img_msg = Image()
        img_msg.header.stamp = self.get_clock().now().to_msg()
        img_msg.header.frame_id = 'bmw_x3/camera_link'
        img_msg.height = int(height)
        img_msg.width = int(width)
        img_msg.encoding = 'bgr8'
        img_msg.is_bigendian = 0
        img_msg.step = int(width) * 3
        img_msg.data = bgr_bytes
        self.camera_pub.publish(img_msg)

    def publish_scan(self, ranges, fov=None, stamp=None):
        if len(ranges) > 720:
            stride = max(1, len(ranges) // 720)
            ranges = ranges[::stride]

        scan_msg = LaserScan()
        scan_msg.header.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        scan_msg.header.frame_id = 'bmw_x3/base_link'
        fov_rad = float(fov) if fov is not None else math.radians(270.0)
        scan_msg.angle_min = -fov_rad / 2.0
        scan_msg.angle_max = fov_rad / 2.0
        scan_msg.angle_increment = fov_rad / max(len(ranges) - 1, 1)
        scan_msg.range_min = 0.2
        scan_msg.range_max = 30.0
        # Webots Lidar scans Left -> Right (+fov/2 -> -fov/2); reverse to CCW for ROS 2
        scan_msg.ranges = [float(r) for r in reversed(ranges)]
        self.scan_pub.publish(scan_msg)

    def publish_odom(self, x, y, yaw, speed_kmh, stamp=None):
        now_msg = stamp if stamp is not None else self.get_clock().now().to_msg()
        qz = math.sin(float(yaw) / 2.0)
        qw = math.cos(float(yaw) / 2.0)

        odom_msg = Odometry()
        odom_msg.header.stamp = now_msg
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'bmw_x3/base_link'
        odom_msg.pose.pose.position.x = float(x)
        odom_msg.pose.pose.position.y = float(y)
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.x = 0.0
        odom_msg.pose.pose.orientation.y = 0.0
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.twist.twist.linear.x = float(speed_kmh / 3.6)
        self.odom_pub.publish(odom_msg)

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

    def destroy_node(self):
        self._stop_event.set()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    bridge = F1TenthRos2Bridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
