"""Evaluation-only Gazebo truth and time-aligned ROS motion measurements."""
import argparse
from collections import deque
import csv
import math
from pathlib import Path
import time

from geometry_msgs.msg import PoseStamped, Twist
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def wrap(angle):
    return (angle + math.pi) % (2*math.pi) - math.pi


def planar(pose):
    p, q = pose.position, pose.orientation
    return np.array((p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))


def relative(a, b):
    d = b-a
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array((c*d[0]+s*d[1], -s*d[0]+c*d[1], wrap(d[2])))


def at(samples, stamp, tolerance=.06):
    ordered = sorted(samples, key=lambda sample: sample[0])
    before = next((item for item in reversed(ordered) if item[0] <= stamp), None)
    after = next((item for item in ordered if item[0] >= stamp), None)
    if before is None or after is None or max(stamp-before[0], after[0]-stamp) > tolerance:
        raise ValueError(f'No bracketing poses at {stamp:.3f}')
    t0, p0 = before
    t1, p1 = after
    if t1 == t0:
        return p0.copy()
    delta = p1-p0
    delta[2] = wrap(delta[2])
    return p0 + (stamp-t0)/(t1-t0)*delta


MOTIONS = {
    'stationary': [(0.,0.,1.0)],
    'forward': [(.20,0.,2.8)],
    'backward': [(-.20,0.,2.8)],
    'turn_90': [(0.,.45,math.pi/2/.45)],
    'turn_180': [(0.,-.45,math.pi/.45)],
    'translate_turn': [(.18,0.,2.5),(0.,.45,math.pi/2/.45)],
    'l_route': [(.20,0.,2.8),(0.,.45,math.pi/2/.45),(.18,0.,2.5)],
}


class Instrument:
    def __init__(self, node):
        self.node = node
        self.clock = 0.
        self.odom = deque(maxlen=12000)
        self.estimate = deque(maxlen=6000)
        self.truth = deque(maxlen=20000)
        self.velocity = (0.,0.)
        self.gz = GazeboNode()
        if not self.gz.subscribe(Pose_V, '/world/residential/dynamic_pose/info', self.receive_truth):
            raise RuntimeError('Could not subscribe to Gazebo truth for evaluation')
        node.create_subscription(Clock, '/clock', lambda m: setattr(self,'clock',seconds(m.clock)),
                                 qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom', self.receive_odom, 20)
        node.create_subscription(PoseStamped, '/navigation/localized_pose', self.receive_estimate, 20)
        self.commands = node.create_publisher(Twist, '/cmd_vel', 10)

    def receive_truth(self, msg):
        rover = next((pose for pose in msg.pose if pose.name == 'rover'), None)
        if rover is not None:
            self.truth.append((msg.header.stamp.sec + msg.header.stamp.nsec*1e-9, planar(rover)))

    def receive_odom(self, msg):
        self.odom.append((seconds(msg.header.stamp), planar(msg.pose.pose)))
        self.velocity = msg.twist.twist.linear.x, msg.twist.twist.angular.z

    def receive_estimate(self, msg):
        self.estimate.append((seconds(msg.header.stamp), planar(msg.pose)))

    def until(self, condition, timeout=30):
        deadline = time.monotonic()+timeout
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError('Evaluation condition timed out')
            rclpy.spin_once(self.node, timeout_sec=.015)

    def send(self, linear=0., angular=0.):
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        self.commands.publish(command)

    def command(self, linear, angular, duration):
        start = self.clock
        next_command = start
        deadline = time.monotonic()+max(5, duration*3)
        while self.clock < start+duration:
            if time.monotonic() > deadline:
                raise TimeoutError('Simulation clock stopped advancing')
            if self.clock >= next_command:
                self.send(linear, angular)
                next_command = self.clock+.05
            rclpy.spin_once(self.node, timeout_sec=.015)

    def metrics(self, label, start, end):
        truth = tuple(self.truth.copy())
        odom = tuple(self.odom)
        truth0, truth1 = at(truth,start), at(truth,end)
        recorded = relative(truth0,truth1)
        wheel = relative(at(odom,start),at(odom,end))
        row = {'trial':label, 'duration_s':end-start}
        for name, pose in [('truth',recorded),('wheel',wheel)]:
            for field,value in zip(('x_m','y_m','yaw_deg'),(*pose[:2],math.degrees(pose[2]))):
                row[f'{name}_{field}'] = value
        row.update(wheel_position_error_m=np.linalg.norm(wheel[:2]-recorded[:2]),
                   wheel_heading_error_deg=abs(math.degrees(wrap(wheel[2]-recorded[2]))),
                   final_linear_mps=self.velocity[0],final_angular_radps=self.velocity[1])
        if self.estimate:
            estimate = tuple(self.estimate)
            corrected = relative(at(estimate,start,.22),at(estimate,end,.22))
            row.update(corrected_position_error_m=np.linalg.norm(corrected[:2]-recorded[:2]),
                       corrected_heading_error_deg=abs(math.degrees(wrap(corrected[2]-recorded[2]))))
        return row


def write_rows(path, rows):
    with Path(path).open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv')
    parser.add_argument('--corrected',action='store_true')
    parser.add_argument('--only',nargs='+',choices=tuple(MOTIONS))
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('evaluate_wheel_odometry')
    instrument=Instrument(node)
    rows=[]
    try:
        instrument.until(lambda:instrument.clock > .5 and instrument.odom and instrument.truth
                         and (not args.corrected or instrument.estimate))
        instrument.command(0.,0.,1.0)
        for name in args.only or MOTIONS:
            segments = MOTIONS[name]
            start = instrument.clock-.18
            for linear, angular, duration in segments:
                instrument.command(linear,angular,duration)
                instrument.command(0.,0.,.65)
            end = instrument.clock-.18
            row=instrument.metrics(name,start,end)
            row['commands']=str(segments)
            rows.append(row)
            print(row,flush=True)
        write_rows(args.csv,rows)
    finally:
        instrument.send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
