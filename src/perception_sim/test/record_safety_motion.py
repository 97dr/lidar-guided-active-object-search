"""Record ROS motion continuously, independently of Gazebo fixture RPC calls."""
import argparse
import json
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

from safety_trace import seconds


def record(root):
    rclpy.init()
    node = rclpy.create_node('independent_motion_audit')
    clock = [0.]
    commands, odometry = [], []
    node.create_subscription(Clock, '/clock', lambda msg: clock.__setitem__(0, seconds(msg.clock)),
                             qos_profile_sensor_data)
    node.create_subscription(Twist, '/cmd_vel', lambda msg: commands.append(
        [clock[0], time.monotonic(), msg.linear.x, msg.angular.z]), 100)
    node.create_subscription(Odometry, '/odom', lambda msg: odometry.append(
        [seconds(msg.header.stamp), time.monotonic(), msg.twist.twist.linear.x,
         msg.twist.twist.angular.z]), 100)
    deadline = time.monotonic() + 270.
    try:
        while not (root/'motion-complete').exists() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        (root/'independent-motion.json').write_text(json.dumps(dict(commands=commands, odometry=odometry)))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    record(parser.parse_args().root)
