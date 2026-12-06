"""Validate a fresh Phase 4B run and its logged state transitions without target poses."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


def validate(path, expect, require_move, require_live):
    rows = [json.loads(line) for line in Path(path).read_text().splitlines()]
    run = next(row for row in rows if row['kind'] == 'run')
    finish = next(row for row in rows if row['kind'] == 'finished')
    decisions = [row for row in rows if row['kind'] == 'decision']
    results = [row for row in rows if row['kind'] == 'result']
    assert len(decisions) == len(results) == finish['attempts']
    assert finish['attempts'] <= run['max_views']
    if expect:
        assert finish['outcome'] == expect, finish
    if require_move:
        assert any(row['selected_id'] is not None and row['navigation'] == 'succeeded'
                   for row in results), results
    if require_live:
        assert any(row.get('live_hits', 0) > 0
                   and row.get('candidate_headings_excluded_by_live', 0) > 0
                   for row in decisions), decisions

    dispatched = [row['selected_id'] for row in decisions if row['selected_id'] is not None]
    assert len(dispatched) == len(set(dispatched)), dispatched
    for row in results:
        if row['observation'] == 'negative':
            assert row['frames'] >= 3 and row['capture_s'] > 0.
            assert row['outside_after'] >= row['outside_before']
            assert row['likelihood_nonzero'] >= 0
        if row['observation'] in ('invalid', 'unavailable'):
            assert row['entropy_before'] == row['entropy_after']
            assert row['outside_before'] == row['outside_after']
        if row['selected_id'] is not None and row['policy'] == 'nbv':
            assert np.isclose(row['utility'], row['expected_detection'] - run['travel_weight']
                              * (row['travel_m'] + row['rotation_equivalent_m']))
            if row['alternate'] is not None:
                assert row['utility'] >= row['alternate']['utility'] - 1e-8
    if finish['outcome'] == 'target_confirmed':
        assert results[-1]['observation'] == 'confirmed'
        assert np.isfinite(results[-1]['observed_position']).all()
    print(f"{run['policy']} {finish['outcome']}, {len(results)} attempts, entropy "
          f"{run['prior_entropy']:.4f} → {finish['entropy']:.4f}, outside {finish['outside']:.4f}",
          flush=True)
    for row in results:
        print('  ', row['decision'], row['selected_id'], row['navigation'], row['observation'],
              f"decision {row['planning_ms']:.1f} ms",
              'live exclusions', row.get('candidate_headings_excluded_by_live', 0), flush=True)


def insert_fixture(node, deadline, shifted, *, settle_wall=0.):
    """Evaluation-only physical obstacle, introduced after loading the static prior."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.transport13 import Node as GazeboNode

    simulator = GazeboNode()
    fixture = EntityFactory(sdf='''<sdf version="1.9"><model name="phase4b_live_fixture">
      <static>true</static><pose>0.74 0.23 0.23 0 0 0</pose><link name="body">
      <collision name="box"><geometry><box><size>.24 .46 .46</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>.24 .46 .46</size></box></geometry></visual>
      </link></model></sdf>''')
    available = False
    while not available and time.monotonic() < deadline:
        available, result = simulator.request('/world/residential/create', fixture,
                                              EntityFactory, Boolean, 1200)
    assert available and result.data
    if shifted:
        fixture.sdf = fixture.sdf.replace('0.74 0.23 0.23', '-0.67 0.43 0.23').replace(
            'phase4b_live_fixture', 'phase4b_live_fixture_west')
        available, result = simulator.request('/world/residential/create', fixture,
                                              EntityFactory, Boolean, 3000)
        assert available and result.data
    settle_until = time.monotonic() + settle_wall
    while time.monotonic() < settle_until:
        rclpy.spin_once(node, timeout_sec=.10)
    start_trial(node)


def start_trial(node):
    client = node.create_client(Trigger, '/active_search/start')
    assert client.wait_for_service(timeout_sec=10.)
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
    assert future.result() is not None and future.result().success


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log')
    parser.add_argument('--expect')
    parser.add_argument('--require-move', action='store_true')
    parser.add_argument('--insert-obstacle', action='store_true',
                        help='Use only in an isolated trial with autostart:=false')
    parser.add_argument('--shifted-obstacle', action='store_true',
                        help='Add a second fixture near another plausible departure direction')
    parser.add_argument('--settle-wall', type=float, default=0.,
                        help='Wait this many wall seconds after fixture insertion before Start')
    parser.add_argument('--cancel-active', action='store_true')
    parser.add_argument('--timeout', type=float, default=190.)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('check_active_search')
    seen, navigation = [], []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/active_search/status',
                             lambda msg: seen.append(json.loads(msg.data)), qos)
    node.create_subscription(String, '/navigation/status',
                             lambda msg: navigation.append(json.loads(msg.data)), qos)
    cancel = node.create_client(Trigger, '/active_search/cancel') if args.cancel_active else None
    cancelled = False
    deadline = time.monotonic() + args.timeout
    try:
        if args.insert_obstacle:
            insert_fixture(node, deadline, args.shifted_obstacle, settle_wall=args.settle_wall)
        while not any(status['state'] == 'finished' for status in seen):
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Search did not finish; latest status {seen[-1:]}')
            rclpy.spin_once(node, timeout_sec=.20)
            if (cancel is not None and not cancelled and seen and navigation
                    and seen[-1]['state'] == 'navigation'
                    and navigation[-1]['state'] == 'navigating'):
                assert cancel.wait_for_service(timeout_sec=3.)
                result = cancel.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, result, timeout_sec=5.)
                assert result.result() is not None and result.result().success
                cancelled = True
        subscriptions = node.get_subscriber_names_and_types_by_node('residential_active_search', '/')
        publishers = node.get_publisher_names_and_types_by_node('residential_active_search', '/')
        names = {name for name, _ in subscriptions}
        assert names >= {'/scan', '/navigation/localized_pose', '/target/position', '/target/status'}
        assert all(not name.startswith(('/world/', '/model/', '/gazebo/')) for name in names)
        assert '/cmd_vel' not in {name for name, _ in publishers}
        validate(args.log, args.expect, args.require_move, args.insert_obstacle)
        if args.cancel_active:
            assert cancelled and navigation[-1]['state'] == 'cancelled', navigation[-1]
        if args.expect in ('time_budget', 'simulation_time_budget'):
            assert navigation and navigation[-1]['state'] == 'cancelled', navigation[-1:]
        if args.shifted_obstacle:
            rows = [json.loads(line) for line in Path(args.log).read_text().splitlines()]
            assert any(row.get('best_without_live_evidence') is not None
                       and row['best_without_live_evidence'] != row.get('best_with_live_evidence')
                       for row in rows)
        print('Search graph audit passed (sensor/navigation inputs, no simulator pose or velocity output)',
              flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
