#!/usr/bin/env python3
"""Exercise the LaserScan, odometry and velocity bridges in a fresh arena."""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def wait_for(node, predicate, seconds):
    deadline = time.monotonic() + seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return False


def check(node):
    scan = None
    odom = None

    def receive_scan(message):
        nonlocal scan
        scan = message

    def receive_odom(message):
        nonlocal odom
        odom = message

    def valid_scan():
        return (scan is not None and scan.header.frame_id == 'lidar_link'
                and len(scan.ranges) == 360
                and any(scan.range_min <= distance <= scan.range_max
                        for distance in scan.ranges))

    node.create_subscription(LaserScan, '/scan', receive_scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', receive_odom, 10)
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)

    if not wait_for(node, lambda: valid_scan() and odom is not None
                    and publisher.get_subscription_count() > 0, 30):
        raise RuntimeError('Expected a valid /scan, /odom and a /cmd_vel subscriber')

    start = odom.pose.pose.position
    start_stamp = scan.header.stamp
    front_range = scan.ranges[len(scan.ranges) // 2]
    command = Twist()
    command.linear.x = 0.25

    def drive():
        publisher.publish(command)
        position = odom.pose.pose.position
        return math.hypot(position.x - start.x, position.y - start.y) > 0.25

    def stopped():
        publisher.publish(Twist())
        velocity = odom.twist.twist
        return abs(velocity.linear.x) < 0.03 and abs(velocity.angular.z) < 0.05

    moving = False
    stationary = False
    try:
        moving = wait_for(node, drive, 8)
    finally:
        if rclpy.ok():
            publisher.publish(Twist())
            stationary = wait_for(node, stopped, 5)

    if not moving or not stationary:
        raise RuntimeError('Expected /cmd_vel to move the rover at least 0.25 m and stop it')
    if not valid_scan() or scan.header.stamp == start_stamp:
        raise RuntimeError('Expected fresh LiDAR scans during the drive')
    if (not math.isfinite(front_range)
            or not wait_for(node, lambda: valid_scan()
                            and scan.ranges[len(scan.ranges) // 2] < front_range - 0.12, 3)):
        raise RuntimeError('Expected the forward LiDAR range to fall as the rover moved')
    print('PASS: 360-ray LiDAR, decreasing forward range, odometry displacement > 0.25 m, and stop')


def main():
    rclpy.init()
    node = rclpy.create_node('perception_sim_check')
    try:
        check(node)
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        print(f'FAIL: {error}', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
