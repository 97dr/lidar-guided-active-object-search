"""Sequential, fresh-process Phase 4C evaluator. Source the Jazzy workspace first."""
import argparse
from collections import deque
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np

from phase4c_metrics import summarize


POLICIES = ('fixed', 'nearest', 'nbv')
DEVELOPMENT = ('behind', 'under_sofa')
# Selected by room and physical support before running any policy.
PILOT = {
    'hall-floor': '1.20,-0.22,0,55',
    'living-clutter': '-1.20,0.97,0.005,35',
    'coffee-surface': '-1.72,1.38,0.376,15',
    'dining-clutter': '2.22,-1.86,0,40',
    'kitchen-clutter': '2.55,1.44,0.008,20',
    'sofa-edge': '-2.63,1.81,0.005,100',
}


def matrix(suite):
    if suite == 'pilot':
        return [(name, value, policy, 6, .012, True, False)
                for name, value in [*PILOT.items(), ('absent', 'none')] for policy in POLICIES]
    if suite == 'budget':
        return [(target, target, 'nbv', budget, .012, True, False)
                for budget in (6, 12, 20) for target in DEVELOPMENT]
    if suite == 'lambda':
        return [(target, target, 'nbv', 6, weight, True, False)
                for weight in (0., .006, .012, .024) for target in DEVELOPMENT]
    return [(fixture, 'none', 'nbv', 3, .012, live, fixture)
            for fixture in ('one-fixture', 'two-fixtures') for live in (False, True)]


@contextmanager
def launch_trial(command, output):
    process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                               start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=12.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=8.)
        # The parent can exit before its headless children have finished.
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass


def audit_plan_display(node, directory, navigation):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from visualization_msgs.msg import Marker, MarkerArray

    topics = {'original_path': Marker, 'updated_path': Marker, 'replan_history': MarkerArray}
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    samples = {}
    for name, cls in topics.items():
        node.create_subscription(cls, f'/navigation/{name}',
                                 lambda msg, key=name: samples.__setitem__(key, msg), durable)
    deadline = time.monotonic() + 5
    while len(samples) < len(topics) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    history = samples.get('replan_history')
    replans = [row for row in navigation if row['event'] == 'path_replanned']
    latest = samples.get('updated_path')
    latest_matches_plan = (
        [(p.x, p.y) for p in latest.points] == [tuple(p) for p in replans[-1]['points']]
        if latest and replans else None
    )
    result = dict(
        rviz_subscriptions=[name for name in topics if any('rviz' in info.node_name for info in
                             node.get_subscriptions_info_by_topic(f'/navigation/{name}'))],
        original_points=len(samples['original_path'].points) if 'original_path' in samples else 0,
        latest_points=len(samples['updated_path'].points) if 'updated_path' in samples else 0,
        history_ids=[msg.id for msg in history.markers if msg.action == Marker.ADD] if history else [],
        valid_replan_ids=[row.get('plan_id') for row in replans],
        latest_matches_plan=latest_matches_plan)
    (directory/'display-verification.json').write_text(json.dumps(result, indent=2))


def collect(directory, fixture, capture, wall_limit, screenshots=False, resources=False, contacts=False, adaptive=False, safety_audit=False, verify_plan_display=False):
    import rclpy
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GazeboNode
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String

    from check_active_search import insert_fixture

    rclpy.init()
    node = rclpy.create_node('phase4c_evaluator')
    gz = GazeboNode()
    safety_trace = None
    fixture_requests = []
    if safety_audit:
        from safety_trace import SafetyTrace
        safety_trace = SafetyTrace(node, GazeboNode())
    truth = []
    localized = []
    statuses = []
    rgb, depth = deque(maxlen=24), deque(maxlen=24)
    saved = set()
    decision_capture = False
    captured_adaptive = set()

    def truth_callback(msg):
        rover = next((item.position for item in msg.pose if item.name == 'rover'), None)
        if rover is not None:
            truth.append((msg.header.stamp.sec + msg.header.stamp.nsec / 1e9, (rover.x, rover.y)))

    truth_topic = '/world/residential/dynamic_pose/info'
    assert gz.subscribe(Pose_V, truth_topic, truth_callback)
    navigation = []
    if adaptive:
        node.create_subscription(String, '/navigation/adaptive_events',
                                 lambda msg: navigation.append(json.loads(msg.data)), 30)
    contact_count, contact_pairs = {}, {}
    contact_topics = [
        f'/world/residential/model/rover/link/{link}/sensor/audit_{link}_{collider}/contact'
        for link, collider in (('base_link', 'chassis'), ('base_link', 'rear_ball'),
                               ('left_wheel', 'collision'), ('right_wheel', 'collision'))
    ]
    if contacts:
        from gz.msgs10.contacts_pb2 import Contacts

        def monitor(topic):
            def receive(msg):
                contact_count[topic] = contact_count.get(topic, 0) + 1
                for event in msg.contact:
                    pair = ' / '.join(sorted((event.collision1.name, event.collision2.name)))
                    contact_pairs[pair] = contact_pairs.get(pair, 0) + 1
            return receive

        for topic in contact_topics:
            assert gz.subscribe(Contacts, topic, monitor(topic))
    node.create_subscription(String, '/target/status',
                             lambda msg: statuses.append(json.loads(msg.data)), 20)
    clock = [0.]
    sampling = dict(start=None, end=None, peak_rss_kib=None)
    if resources:
        from geometry_msgs.msg import PoseStamped
        from rosgraph_msgs.msg import Clock

        def receive_clock(msg):
            clock[0] = msg.clock.sec + msg.clock.nanosec / 1e9

        node.create_subscription(Clock, '/clock', receive_clock, qos_profile_sensor_data)

        def receive_localized(msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            if stamp > 0. and msg.header.frame_id == 'map':
                localized.append((stamp, msg.pose.position.x, msg.pose.position.y))

        node.create_subscription(PoseStamped, '/navigation/localized_pose', receive_localized, 20)
    if capture:
        node.create_subscription(Image, '/rgbd/image', lambda msg: rgb.append(msg), qos_profile_sensor_data)
        node.create_subscription(Image, '/rgbd/depth_image', lambda msg: depth.append(msg), qos_profile_sensor_data)

        def calibration(msg):
            file = directory / 'camera.json'
            if not file.exists():
                file.write_text(json.dumps(dict(width=msg.width, height=msg.height, k=list(msg.k))))

        node.create_subscription(CameraInfo, '/rgbd/camera_info', calibration, qos_profile_sensor_data)

    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

    def save_frames(row):
        import cv2
        capture_stamp = row.get('capture_s')
        if capture_stamp is None:
            return
        images = [min(queue, key=lambda msg: abs(stamp(msg) - capture_stamp), default=None)
                  for queue in (rgb, depth)]
        if any(msg is None or abs(stamp(msg) - capture_stamp) > .002 for msg in images):
            return
        image, range_image = images
        stem = directory / f"view-{row['decision']:02d}-{row['observation']}"
        pixels = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
        pixels = pixels[:, :image.width * 3].reshape(image.height, image.width, 3)
        cv2.imwrite(str(stem) + '.png', pixels[..., ::-1] if image.encoding == 'rgb8' else pixels)
        ranges = np.ndarray((range_image.height, range_image.width), dtype=np.float32,
                            buffer=bytes(range_image.data), strides=(range_image.step, 4))
        np.save(str(stem) + '-depth.npy', ranges)
        mm = np.where(np.isfinite(ranges), np.clip(ranges * 1000., 0., 65535.), 0.).astype(np.uint16)
        cv2.imwrite(str(stem) + '-depth-mm.png', mm)
        saved.add(row['decision'])

    path = directory / 'decisions.jsonl'
    deadline = time.monotonic() + wall_limit
    rows = []
    gate = None
    pid = None
    next_sample = 0.
    try:
        if fixture in ('temporary-gate', 'persistent-gate', 'b14-delayed', 'b14-near', 'b14-temporary', 'b14-trap', 'adaptive-b', 'adaptive-c', 'adaptive-temporary', 'adaptive-cleared'):
            from phase5_gate import Gate
            gate = Gate(node, fixture in ('temporary-gate', 'b14-temporary', 'adaptive-temporary', 'adaptive-cleared'), deadline,
                        delayed=fixture in ('b14-delayed', 'b14-temporary'),
                        near_observation=fixture in ('b14-near', 'b14-trap'), trapped=fixture == 'b14-trap',
                        adaptive=fixture.startswith('adaptive-'), complete=fixture == 'adaptive-c',
                        remove_on_brake=fixture == 'adaptive-cleared')
        elif fixture:
            insert_fixture(node, min(deadline, time.monotonic() + 30.),
                           fixture == 'two-fixtures', settle_wall=4.)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.06)
            if not path.exists():
                continue
            lines = path.read_text().splitlines(keepends=True)
            rows = [json.loads(line) for line in lines if line.endswith('\n')]
            if resources and rows:
                now = time.monotonic()
                if clock[0] > 0. and any(row['kind'] == 'decision' for row in rows):
                    if sampling['start'] is None:
                        sampling['start'] = (clock[0], now)
                    sampling['end'] = (clock[0], now)
                if now >= next_sample:
                    next_sample = now + .4
                    if pid is None:
                        match = re.search(r'\[residential_active_search-\d+\]: process started with pid \[(\d+)\]',
                                          (directory / 'launch.log').read_text(errors='replace'))
                        pid = int(match[1]) if match else None
                    if pid is not None:
                        try:
                            rss = re.search(r'^VmRSS:\s+(\d+)', Path(f'/proc/{pid}/status').read_text(), re.M)
                        except OSError:
                            rss = None
                        if rss:
                            sampling['peak_rss_kib'] = max(sampling['peak_rss_kib'] or 0, int(rss[1]))
            if gate is not None:
                spawned = gate.spawned
                removed = gate.removed
                before = safety_trace.clock if safety_trace else None
                gate.update(rows, navigation)
                if safety_trace and (spawned != gate.spawned or removed != gate.removed):
                    fixture_requests.append(dict(action='create' if not spawned else 'remove',
                                                 fixture=fixture, goal_id=1, before_sim_s=before,
                                                 after_sim_s=safety_trace.clock))
                if not spawned and gate.spawned:
                    trigger = next((row for row in rows
                                    if row['kind'] == 'decision' and (row.get('selected_id') is not None
                                        or fixture in ('b14-near', 'b14-trap'))), {})
                    (directory / 'fixture-event.json').write_text(json.dumps(dict(
                        fixture=fixture, after_decision=trigger.get('decision'),
                        trigger_sim_s=trigger.get('sim_s'), measured_sim_s=clock[0])))
                if not removed and gate.removed:
                    (directory / 'fixture-removed.json').write_text(json.dumps(dict(clock_s=clock[0])))
            if capture:
                for row in rows:
                    if row['kind'] == 'result' and row['decision'] not in saved:
                        save_frames(row)
            if screenshots:
                if adaptive and not verify_plan_display:
                    def capture_windows(root, _partition, suffix=''):
                        script = Path(__file__).with_name('adaptive_capture.py')
                        return subprocess.run([sys.executable, str(script), str(root), '--suffix=' + suffix],
                                              check=False).returncode == 0
                else:
                    from phase5_capture import capture as capture_windows
                dispatched = rows and rows[-1]['kind'] == 'decision' and rows[-1]['selected_id'] is not None
                if dispatched and not decision_capture:
                    decision_capture = bool(capture_windows(directory, os.environ['GZ_PARTITION'], '-decision')) or adaptive
                for name in ('path_replanned', 'viewpoint_unreachable'):
                    if name not in captured_adaptive and any(row['event'] == name for row in navigation):
                        capture_windows(directory, os.environ['GZ_PARTITION'], '-' + name)
                        captured_adaptive.add(name)
                if rows and rows[-1]['kind'] == 'finished':
                    capture_windows(directory, os.environ['GZ_PARTITION'])
            if rows and rows[-1]['kind'] == 'finished':
                if verify_plan_display:
                    audit_plan_display(node, directory, navigation)
                break
        else:
            raise TimeoutError('Evaluator reached its wall limit without a terminal decision')
    finally:
        if safety_trace:
            safety_trace.write(directory / 'safety-trace.json')
            (directory / 'fixture-requests.json').write_text(json.dumps(fixture_requests, indent=2))
        if adaptive:
            (directory / 'navigation.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in navigation))
        if contacts:
            for topic in contact_topics:
                gz.unsubscribe(topic)
            (directory / 'contacts.json').write_text(json.dumps(dict(
                messages=contact_count, collision_pairs=contact_pairs), indent=2))
        if resources:
            start, end = sampling['start'], sampling['end']
            if start and end and end[1] > start[1]:
                sampling['real_time_factor'] = (end[0] - start[0]) / (end[1] - start[1])
            (directory / 'resources.json').write_text(json.dumps(sampling, indent=2))
        inputs = node.get_subscriber_names_and_types_by_node('residential_active_search', '/')
        outputs = node.get_publisher_names_and_types_by_node('residential_active_search', '/')
        (directory / 'graph.json').write_text(json.dumps({
            'inputs': inputs, 'outputs': outputs, 'clock_publishers': node.count_publishers('/clock'),
        }, indent=2))
        gz.unsubscribe(truth_topic)
        (directory / 'truth-track.json').write_text(json.dumps(truth))
        if resources and localized and len(truth) > 1:
            stamps = np.array([item[0] for item in truth])
            xy = np.array([item[1] for item in truth])
            stamps, indices = np.unique(stamps, return_index=True)
            estimates = np.asarray(localized)
            estimates = estimates[(estimates[:, 0] >= stamps[0]) & (estimates[:, 0] <= stamps[-1])]
            if len(estimates):
                ref = np.column_stack([np.interp(estimates[:, 0], stamps, xy[indices, axis])
                                       for axis in (0, 1)])
                errors = np.linalg.norm(estimates[:, 1:] - ref, axis=1)
                (directory / 'localization.json').write_text(json.dumps(dict(
                    samples=len(errors), median_localization_xy_m=float(np.median(errors)),
                    max_localization_xy_m=float(np.max(errors)))))
        (directory / 'observer.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in statuses))
        node.destroy_node()
        rclpy.try_shutdown()


def run(directory, spec, domain, wall_limit, gui=False, *, start_pose='default',
        sim_seconds=145., capture=False, collect_tail=(), launch_tail=(), environment='a'):
    from perception_sim.residential_target import ENHANCED_PRESETS, pose

    name, target, policy, budget, weight, live, fixture = spec
    directory.mkdir()
    reference = None
    if environment in ('b', 'b14'):
        from perception_sim.multiroom_scenarios import TARGETS, TARGETS_14
        presets, bounds = (TARGETS_14, (6.86, 4.86)) if environment == 'b14' else (TARGETS, (4.86, 3.86))
    else:
        presets, bounds = ENHANCED_PRESETS, (3.69, 3.09)
    if target != 'none':
        x, y, z, _, _, yaw = pose(target, '', presets, bounds=bounds)
        reference = [x + .043 * np.cos(yaw), y + .043 * np.sin(yaw), z + .024]
    meta = dict(scenario=name, seed=None, target=target, policy=policy, budget=budget,
                travel_weight=weight, live_constraints=live, reference_marker_m=reference,
                fixtures=fixture or None, start_pose=start_pose, sim_seconds=sim_seconds)
    (directory / 'metadata.json').write_text(json.dumps(meta, indent=2))
    os.environ.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'phase4c_{os.getpid()}_{directory.name}')
    command = ['ros2', 'launch', 'perception_sim', 'residential_active_search.launch.py',
               f'target:={target}', f'policy:={policy}', f'max_views:={budget}',
               f'travel_weight:={weight}', f'live_constraints:={str(live).lower()}',
               f'autostart:={str(not fixture).lower()}', f'sim_seconds:={sim_seconds}', 'max_seconds:=230.0',
               f'start:={start_pose}',
               f'decision_log:={directory / "decisions.jsonl"}',
               f'gui:={str(gui).lower()}', f'rviz:={str(gui).lower()}', *launch_tail]
    if environment != 'a':
        command.append(f'environment:={environment}')
    start = time.monotonic()
    with (directory / 'launch.log').open('w') as output, launch_trial(command, output):
        # A fresh evaluator process also isolates DDS and Gazebo transport initialization.
        collect_args = [sys.executable, __file__, '_collect', str(directory), str(wall_limit)]
        if fixture:
            collect_args.extend(('--fixtures', fixture))
        if name in DEVELOPMENT or gui or capture:
            collect_args.append('--capture')
        instrument = subprocess.run([*collect_args, *collect_tail], stdout=output, stderr=subprocess.STDOUT)
        elapsed = time.monotonic() - start
    path = directory / 'decisions.jsonl'
    rows = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    track = directory / 'truth-track.json'
    truth = json.loads(track.read_text()) if track.exists() else []
    result = summarize(rows, truth, reference, **meta, wall_runtime_s=elapsed,
                       evaluator_exit=instrument.returncode)
    (directory / 'metrics.json').write_text(json.dumps(result, indent=2))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', choices=('pilot', 'budget', 'lambda', 'ablation', '_collect'))
    parser.add_argument('output', type=Path)
    parser.add_argument('wall_pos', nargs='?', type=float)
    parser.add_argument('--wall-limit', type=float, default=245.)
    parser.add_argument('--domain', type=int, default=121)
    parser.add_argument('--scenarios', nargs='+')
    parser.add_argument('--limit', type=int)
    parser.add_argument('--fixtures', choices=('one-fixture', 'two-fixtures', 'temporary-gate', 'persistent-gate', 'b14-delayed', 'b14-near', 'b14-temporary', 'b14-trap', 'adaptive-b', 'adaptive-c', 'adaptive-temporary', 'adaptive-cleared'))
    parser.add_argument('--capture', action='store_true')
    parser.add_argument('--resources', action='store_true')
    parser.add_argument('--contacts', action='store_true')
    parser.add_argument('--adaptive', action='store_true')
    parser.add_argument('--safety-audit', action='store_true')
    parser.add_argument('--verify-plan-display', action='store_true')
    parser.add_argument('--screenshots', action='store_true')
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    output = args.output.resolve()
    if args.suite == '_collect':
        collect(output, args.fixtures, args.capture, args.wall_pos, args.screenshots, args.resources, args.contacts, args.adaptive, args.safety_audit, args.verify_plan_display)
        return
    for setting, default in [('LIBGL_ALWAYS_SOFTWARE', '1'), ('GALLIUM_DRIVER', 'llvmpipe'),
                             ('QT_QPA_PLATFORM', 'xcb')]:
        os.environ.setdefault(setting, default)
    sequence = [spec for spec in matrix(args.suite)
                if args.scenarios is None or spec[0] in args.scenarios]
    if args.domain < 0 or args.domain + len(sequence[:args.limit]) > 233:
        parser.error('Trial domains must fit in the range 0 through 232')
    output.mkdir(parents=True)
    with (output / 'summary.jsonl').open('x', buffering=1) as summary:
        for number, spec in enumerate(sequence[:args.limit]):
            result = run(output / f'{number:02d}-{spec[0]}-{spec[2]}', spec, args.domain + number,
                         args.wall_limit, args.gui)
            print(json.dumps(result), file=summary)
            print(spec, result['termination'], round(result['wall_runtime_s'], 1), flush=True)


if __name__ == '__main__':
    main()
