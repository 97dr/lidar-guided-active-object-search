"""Correlate planner timestamps with ROS motion and native Gazebo contact traces."""
import argparse
import json
from pathlib import Path

import numpy as np

from perception_sim.navigation import BODY_RADIUS


def metrics(folder):
    data = json.loads((folder/'safety-trace.json').read_text())
    requests = json.loads((folder/'fixture-requests.json').read_text())
    truth = data['truth']
    native_track = folder/'truth-track.json'
    if not truth and native_track.exists():
        truth = [[stamp, *xy] for stamp, xy in json.loads(native_track.read_text())]
    track = np.asarray(truth).reshape(-1, 3)
    motion_file = folder/'independent-motion.json'
    motion_data = json.loads(motion_file.read_text()) if motion_file.exists() else data
    cmd = np.asarray(motion_data['commands'])
    odom = np.asarray(motion_data['odometry'])
    log = folder/'plans.jsonl'
    if not log.exists():
        log = folder/'navigation.jsonl'
    events = [json.loads(line) for line in log.read_text().splitlines()]
    configs = {'history_carton_one': ((-1.45, .15), (.16, .24)),
               'history_carton_two': ((-1.1, .14), (.16, .24)),
               'adaptive-b': ((-3.5, .925), (.525, .225)),
               'adaptive-c': ((-4.225, 2.025), (.275, .21))}
    if requests and 'goal_id' not in requests[0]:
        for index, rq in enumerate(requests):
            rq['goal_id'] = index // 2 + 1
            rq['fixture'] = ('history_carton_one', 'history_carton_two')[index // 2]
            rq['after_sim_s'] = (rq['before_sim_s'] or 0.) + .05
    rows = []
    verification_file = folder/'verification.json'
    verification = json.loads(verification_file.read_text()) if verification_file.exists() else {}
    for create in (rq for rq in requests if rq['action'] == 'create'):
        goal, fixture = create['goal_id'], create['fixture']
        center, half = configs[fixture]
        removal = next((rq for rq in requests if rq['action'] == 'remove' and rq['goal_id'] == goal), {})
        start = create['before_sim_s']
        end = removal.get('after_sim_s', float('inf'))
        obstacle = next((e for e in events if e.get('goal_id') == goal and e['event'] == 'obstacle_detected'), None)
        stop = next((e for e in events if e.get('goal_id') == goal and e['event'] == 'stop_requested'), None)
        settled = next((e for e in events if e.get('goal_id') == goal and e['event'] == 'actual_stop'), None)
        replanned = next((e for e in events if e.get('goal_id') == goal and e['event'] in
                          ('path_replanned', 'viewpoint_unreachable')), None)
        model = 'phase5_near_gate' if fixture.startswith('adaptive-') else fixture
        presence = {stamp for stamp, names in data.get('fixture_presence', []) if model in names}
        if presence:
            before = track[np.isin(track[:, 0], list(presence))]
            end = max(presence)
        else:
            before = track[(track[:, 0] >= start) & (track[:, 0] <= end)]
        clear = np.linalg.norm(np.maximum(np.abs(before[:, 1:] - center) - half, 0.), axis=1) - BODY_RADIUS
        contacts = [x for x in data['fixture_contacts'] if any(model in name for name in x[1:])]
        row = dict(goal=goal, fixture=fixture, insertion_request_s=start,
                   removal_ack_s=removal.get('after_sim_s'),
                   presence_window_s=[min(presence), max(presence)] if presence else None,
                   initial_clearance_m=float(clear[0]) if len(clear) else None,
                   min_circle_clearance_m=float(clear.min()) if len(clear) else None,
                   fixture_contact_samples=len(contacts),
                   first_contact_s=contacts[0][0] if contacts else None,
                   obstacle_s=obstacle['sim_s'] if obstacle else None,
                   stop_s=stop['sim_s'] if stop else None,
                   settled_s=settled['sim_s'] if settled else None,
                   replan_ms=replanned.get('planning_ms') if replanned else None,
                   replan_event=replanned['event'] if replanned else None)
        if removal and len(track):
            gone = track[(track[:, 0] > end) & (track[:, 0] <= end + 12)]
            if len(gone):
                row['former_box_min_circle_gap_m'] = float(np.linalg.norm(
                    np.maximum(np.abs(gone[:, 1:] - center) - half, 0.), axis=1).min() - BODY_RADIUS)
        if obstacle:
            row['nearest_residual_at_detection_m'] = float(np.linalg.norm(
                np.array(obstacle['hits']) - np.asarray(obstacle['pose'][:2]), axis=1).min())
        if stop and settled and len(track) and len(cmd) and len(odom):
            when, rest = stop['sim_s'], settled['sim_s']
            motion = odom[(odom[:, 0] >= when) & (odom[:, 0] <= rest)]
            zeros = cmd[(cmd[:, 0] >= when - .08) & (cmd[:, 0] <= rest)
                        & np.all(abs(cmd[:, 2:]) < 1e-8, axis=1)]
            output = cmd[(cmd[:, 0] >= when + .045) & (cmd[:, 0] <= rest - .015)]
            # Headerless Twist timestamps use the evaluator's latest /clock.
            xy = [[np.interp(t, track[:, 0], track[:, axis]) for axis in (1, 2)] for t in (when, rest)]
            settled_samples = motion[(abs(motion[:, 2]) < .026) & (abs(motion[:, 3]) < .055)]
            grid = np.arange(when, rest + .01, .05)
            xy_grid = np.column_stack([np.interp(grid, track[:, 0], track[:, axis]) for axis in (1, 2)])
            ground_speed = np.linalg.norm(np.diff(xy_grid, axis=0), axis=1) / .05
            low = next((float(grid[index+1]) for index in range(len(ground_speed)-2)
                        if np.all(ground_speed[index:index+3] < .026)), None)
            row.update(settling_latency_s=rest-when,
                       native_low_speed_latency_s=low-when if low is not None else None,
                       first_zero_cmd_receipt_sim_s=float(zeros[0, 0]) if len(zeros) else None,
                       first_low_velocity_sample_s=float(settled_samples[0, 0]) if len(settled_samples) else None,
                       truth_motion_after_stop_m=float(np.linalg.norm(np.subtract(*xy))),
                       odom_peak_angular_after_request_radps=float(abs(motion[:, 3]).max()) if len(motion) else None,
                       odom_peak_speed_after_request_mps=float(abs(motion[:, 2]).max()) if len(motion) else None,
                       cmd_samples_during_hold=len(output), odom_samples_during_hold=len(motion),
                       nonzero_cmd_samples_during_hold=int(np.any(abs(output[:, 2:]) > 1e-8, axis=1).sum()))
        rows.append(row)
    decisions = folder/'decisions.jsonl'
    search_rows = [json.loads(line) for line in decisions.read_text().splitlines()] if decisions.exists() else []
    final = next((e for e in search_rows if e.get('kind') == 'finished'), None)
    return dict(contact_messages=data['contact_messages'], native_pose_samples=len(track),
                obstructions=rows,
                navigation_outcomes=([row['state'] for row in verification['terminals']]
                                     if 'terminals' in verification else
                                     [[r['selected_id'], r['navigation']] for r in search_rows
                                      if r.get('kind') == 'result' and r.get('selected_id') is not None]),
                final=final)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps({folder.name: metrics(folder) for folder in args.folders}, indent=2))
