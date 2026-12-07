#!/usr/bin/env python3
"""
ROS 2 Jazzy Bridge Node for Webots F1TENTH Simulator.
Bridges between ROS 2 topics (/drive, /scan, /odom) and the Webots simulation loop.
"""

import sys
import os
import json
import socket
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped

class F1TenthRos2Bridge(Node):
    def __init__(self):
        super().__init__('f1tenth_webots_bridge')

        # ROS 2 Publishers & Subscribers
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.drive_sub = self.create_subscription(
            AckermannDriveStamped,
            '/drive',
            self.drive_callback,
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

        # 50 Hz timer to poll telemetry from Webots and publish ROS 2 messages
        self.timer = self.create_timer(0.02, self.poll_telemetry)
        self.get_logger().info('F1TENTH ROS 2 Jazzy Bridge Node online.')

    def drive_callback(self, msg: AckermannDriveStamped):
        speed_kmh = float(msg.drive.speed) * 3.6
        steer_rad = float(msg.drive.steering_angle)
        payload = json.dumps({'speed': speed_kmh, 'steer': steer_rad}).encode('utf-8')
        try:
            self.cmd_sock.sendto(payload, self.webots_cmd_addr)
        except Exception:
            pass

    def poll_telemetry(self):
        try:
            while True:
                # 65536 bytes buffer for full 1080-beam LiDAR scans
                data, _ = self.telemetry_sock.recvfrom(65536)
                msg = json.loads(data.decode('utf-8'))
                self.publish_odom(msg.get('x', 0.0), msg.get('y', 0.0), msg.get('speed', 0.0))
                scan = msg.get('scan', [])
                if scan:
                    self.publish_scan(scan)
        except (BlockingIOError, socket.error):
            pass

    def publish_scan(self, ranges):
        scan_msg = LaserScan()
        scan_msg.header.stamp = self.get_clock().now().to_msg()
        scan_msg.header.frame_id = 'bmw_x3/base_link'
        fov = math.radians(270.0)
        scan_msg.angle_min = -fov / 2.0
        scan_msg.angle_max = fov / 2.0
        scan_msg.angle_increment = fov / max(len(ranges) - 1, 1)
        scan_msg.range_min = 0.2
        scan_msg.range_max = 30.0
        scan_msg.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(scan_msg)

    def publish_odom(self, x, y, speed_kmh):
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'bmw_x3/base_link'
        odom_msg.pose.pose.position.x = float(x)
        odom_msg.pose.pose.position.y = float(y)
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.twist.twist.linear.x = float(speed_kmh / 3.6)
        self.odom_pub.publish(odom_msg)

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
