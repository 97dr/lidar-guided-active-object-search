"""Runtime planner, navigation, and safety trials. Gazebo poses are evaluation only."""
import argparse
import json
import math
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import PoseStamped, Twist
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from nav_msgs.srv import GetPlan
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from audit_enhanced_layout import PACKAGE, box_bounds, clearance
from evaluate_navigation import Instrument, at, relative, wrap, write_rows
from perception_sim.navigation import compose


GOALS = {
    'living':(-1.0,.80,math.pi),
    'kitchen':(2.15,1.82,math.pi/2),
    'dining':(2.20,-.67,-math.pi/2),
}


def goal(pose):
    x,y,heading = pose
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.pose.position.x,msg.pose.position.y = x,y
    msg.pose.orientation.z = math.sin(heading/2)
    msg.pose.orientation.w = math.cos(heading/2)
    return msg


class Test:
    def __init__(self,node):
        self.instrument = Instrument(node)
        self.events = []
        self.commands = []
        self.relay = False
        self.node = node
        qos = QoSProfile(depth=5,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String,'/navigation/status',self.status_callback,qos)
        node.create_subscription(Twist,'/cmd_vel',
                                 lambda m:self.commands.append((time.monotonic(),m)),20)
        self.goals = node.create_publisher(PoseStamped,'/navigation/goal',10)
        self.scan = node.create_publisher(LaserScan,'/evaluation/scan',qos_profile_sensor_data)
        node.create_subscription(LaserScan,'/scan',self.forward_scan,qos_profile_sensor_data)
        self.planner = node.create_client(GetPlan,'/navigation/plan')
        self.canceller = node.create_client(Trigger,'/navigation/cancel')

    def status_callback(self,msg):
        self.events.append((time.monotonic(),json.loads(msg.data)))

    def forward_scan(self,msg):
        if self.relay:
            self.scan.publish(msg)

    def wait(self,condition,timeout=35):
        self.instrument.until(condition,timeout)

    def last(self):
        return self.events[-1][1] if self.events else {}

    def call(self,client,request):
        assert client.wait_for_service(timeout_sec=6)
        f = client.call_async(request)
        self.wait(f.done,8)
        return f.result()

    def start(self,pose):
        self.wait(lambda:self.goals.get_subscription_count()>0
                  and self.last().get('ready_to_observe',False))
        next_id = self.last()['goal_id']+1
        self.goals.publish(goal(pose))
        self.wait(lambda:self.last().get('goal_id',0) == next_id)
        return next_id

    def terminal(self,goal_id,timeout=100):
        self.wait(lambda:self.last().get('goal_id') == goal_id and self.last()['state']
                  in ('succeeded','failed','cancelled','rejected'),timeout)
        return self.last()

    def plans(self):
        grid_path = PACKAGE/'maps/enhanced_residential.yaml'
        from perception_sim.navigation import Grid, Planner, path_length
        grid = Planner(Grid.load(grid_path))
        cases = {
            'direct':((1.,0.,0.),True),
            'detour':((2.15,1.7,0.),True),
            'kitchen_passage':((2.15,1.82,0.),True),
            'inside_sofa':((-2.75,1.65,0.),False),
            'disconnected_under_dining':((2.075,-2.025,0.),False),
            'narrow_edge':((1.89,1.82,0.),False),
        }
        rows=[]
        for label,(location,valid) in cases.items():
            request = GetPlan.Request(start=goal((0.,0.,0.)),goal=goal(location))
            latencies=[]
            for _ in range(5):
                begin=time.perf_counter()
                response=self.call(self.planner,request)
                latencies.append((time.perf_counter()-begin)*1000)
            points=np.array([(p.pose.position.x,p.pose.position.y) for p in response.plan.poses])
            assert bool(len(points)) == valid,label
            nearest=None
            if valid:
                samples=np.vstack([np.linspace(a,b,200) for a,b in zip(points,points[1:])])
                nearest=float(min(grid.clearance[y,x] for x,y in map(grid.grid.index,samples)))
            row={'case':label,'success':valid,'length_m':path_length(points) if valid else None,
                 'roundtrip_ms_median':float(np.median(latencies)), 'clearance_m':nearest}
            print(row,flush=True)
            rows.append(row)
        return rows

    def route(self,label):
        self.wait(lambda:self.instrument.truth and len(self.instrument.odom)>12
                  and self.last().get('ready_to_observe',False))
        start_sim=self.instrument.clock
        self.wait(lambda:self.goals.get_subscription_count()>0)
        start_wall=time.monotonic()
        target=GOALS[label]
        goal_id=self.start(target)
        terminal=self.terminal(goal_id)
        # Wait through braking and allow Gazebo truth to bracket the result.
        self.wait(lambda: self.instrument.clock > start_sim+.2 and
                  (self.last().get('ready_to_observe',False) or time.monotonic()-start_wall > 90),5)
        elapsed_wall=time.monotonic()-start_wall
        end_sim=self.instrument.clock
        all_truth=tuple(self.instrument.truth.copy())
        truth=np.array([p for t,p in all_truth if start_sim <= t <= end_sim])
        comparison_time=end_sim-.20
        truth_final=at(all_truth,comparison_time)
        estimate=at(tuple(self.instrument.estimate),comparison_time,.22)
        wheel_samples=tuple(self.instrument.odom)
        alignment_time=start_sim-.20
        wheel_relative=relative(at(wheel_samples,alignment_time),at(wheel_samples,comparison_time))
        wheel=compose(at(all_truth,alignment_time),wheel_relative)
        match_times=[event['scan_match_ms'] for t,event in self.events if t >= start_wall
                     and event['scan_match_ms'] is not None]
        model=ET.parse(PACKAGE/'worlds/enhanced_residential.sdf')
        solids=[(name,lo,hi) for m in model.findall('./world/model')
                if m.get('name') not in ('floor','rover') for name,lo,hi in box_bounds(m)
                if lo[2] < .32 and hi[2] > 0]
        from perception_sim.navigation import BODY_RADIUS
        row={
            'route':label,'result':terminal['state'],'reason':terminal['reason'],
            'goal_x_m':target[0],'goal_y_m':target[1],'goal_yaw_deg':math.degrees(target[2]),
            'sim_s':end_sim-start_sim,'wall_s':elapsed_wall,
            'rtf':(end_sim-start_sim)/elapsed_wall,
            'planned_m':terminal['path_length_m'],'plan_ms':terminal['planning_ms'],
            'match_ms_median':float(np.median(match_times)),
            'truth_traveled_m':np.linalg.norm(np.diff(truth[:,:2],axis=0),axis=1).sum(),
            'truth_x':truth_final[0],'truth_y':truth_final[1],'truth_yaw_deg':math.degrees(truth_final[2]),
            'goal_error_m':np.linalg.norm(truth_final[:2]-np.array(target[:2])),
            'goal_heading_error_deg':abs(math.degrees(wrap(truth_final[2]-target[2]))),
            'localization_error_m':np.linalg.norm(truth_final[:2]-estimate[:2]),
            'localization_heading_error_deg':abs(math.degrees(wrap(truth_final[2]-estimate[2]))),
            'wheel_error_m':np.linalg.norm(truth_final[:2]-wheel[:2]),
            'estimated_min_body_clearance_m':clearance(truth[:,:2],solids).min()-BODY_RADIUS,
            'stop_linear_mps':self.instrument.velocity[0],'stop_angular_radps':self.instrument.velocity[1],
        }
        print(row,flush=True)
        return [row]

    def safety(self,kind):
        location=(2.,0.,0.)
        if kind == 'stale':
            self.wait(lambda:bool(self.events) and self.instrument.odom
                      and self.goals.get_subscription_count()>0)
            next_id=self.last()['goal_id']+1
            self.goals.publish(goal(location))
            first=self.terminal(next_id,6)
            assert first['state']=='rejected' and 'LiDAR' in first['reason'],first
            print('Missing LiDAR rejection verified',flush=True)
            self.relay=True
        if kind == 'invalid':
            goal_id=self.start((-2.75,1.65,0.))
        else:
            goal_id=self.start(location)
        if kind in ('stale','cancel','blocked'):
            self.wait(lambda: abs(self.instrument.velocity[0]) > .08,10)
            if kind == 'stale':
                self.relay=False
            elif kind == 'cancel':
                assert self.call(self.canceller,Trigger.Request()).success
            else:
                fixture = EntityFactory(sdf='''<sdf version="1.9"><model name="safety_fixture">
                    <static>true</static><pose>1.15 0 .25 0 0 0</pose><link name="body">
                    <collision name="box"><geometry><box><size>.20 .45 .50</size></box></geometry></collision>
                    <visual name="visual"><geometry><box><size>.20 .45 .50</size></box></geometry></visual>
                    </link></model></sdf>''')
                result, response = self.instrument.gz.request(
                    '/world/residential/create',fixture,EntityFactory,Boolean,3000)
                assert result and response.data
        result=self.terminal(goal_id,12)
        expected={'invalid':('rejected','clearance'),'timeout':('failed','timeout'),
                  'stale':('failed','LiDAR'),'cancel':('cancelled','Cancelled'),
                  'blocked':('failed','Live LiDAR')}
        state,partial=expected[kind]
        assert result['state']==state and partial in result['reason'],result
        self.wait(lambda: abs(self.instrument.velocity[0])<.005
                  and abs(self.instrument.velocity[1])<.005,4)
        self.wait(lambda: bool(self.commands)
                  and self.commands[-1][1].linear.x==0. and self.commands[-1][1].angular.z==0.,4)
        row={'case':kind,'state':state,'reason':result['reason'],
             'measured_linear_mps':self.instrument.velocity[0],
             'measured_angular_radps':self.instrument.velocity[1]}
        if kind == 'blocked':
            row['truth_x_m'] = self.instrument.truth[-1][1][0]
            row['estimated_front_gap_m'] = 1.05 - row['truth_x_m'] - .23
            assert row['estimated_front_gap_m'] > .04,row
        print(row,flush=True)
        return [row]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial',choices=('plans','living','kitchen','dining','invalid','timeout','stale','cancel','blocked'))
    parser.add_argument('csv')
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('check_residential_navigation')
    try:
        test=Test(node)
        if args.trial=='plans':
            rows=test.plans()
        elif args.trial in GOALS:
            rows=test.route(args.trial)
        else:
            rows=test.safety(args.trial)
        write_rows(args.csv,rows)
        if args.trial in GOALS:
            assert rows[0]['result']=='succeeded',rows[0]
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
