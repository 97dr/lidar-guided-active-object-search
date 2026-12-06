"""WSLg test of the actual Tk Start, Cancel and Restart control callbacks."""
import argparse
import json
import os
from pathlib import Path
import time
import tkinter as tk

import rclpy
from nav_msgs.msg import Odometry

from perception_sim.demo_dashboard import Dashboard
from phase5_capture import capture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    root = tk.Tk()
    rclpy.init(args=[])
    node = rclpy.create_node('phase5_dashboard_check')
    app = Dashboard(root, node, args.output.resolve(), headless=True)
    velocity = []

    def receive_odom(msg):
        motion = msg.twist.twist
        velocity.append((time.monotonic(), motion.linear.x, motion.angular.z))

    node.create_subscription(Odometry, '/odom', receive_odom, 20)
    stage = 0
    deadline = time.monotonic() + 100.
    evidence = []
    failures = []
    cancelled_at = None

    def check():
        nonlocal stage, cancelled_at
        status = app.status
        try:
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Dashboard control check stalled at stage {stage}: {status}')
            if stage == 0:
                app.start_button.invoke()
                stage += 1
            elif stage == 1 and status.get('state') == 'navigation':
                evidence.append(status.copy())
                app.cancel_button.invoke()
                stage += 1
            elif stage == 2 and status.get('state') == 'finished':
                assert status['outcome'] == 'cancelled'
                if cancelled_at is None:
                    cancelled_at = time.monotonic()
                if (not velocity or velocity[-1][0] < cancelled_at + .65
                        or abs(velocity[-1][1]) >= .026 or abs(velocity[-1][2]) >= .055):
                    root.after(80, check)
                    return
                evidence.append(dict(status, stopped_linear_m_s=velocity[-1][1],
                                     stopped_angular_rad_s=velocity[-1][2]))
                app.scenario.set('Absent target')
                app.policy.set('Nearest unvisited')
                app.budget.set('3')
                app.restart_button.invoke()
                stage += 1
            elif stage == 3 and status.get('state') == 'idle' and app.trial == 2:
                assert status['attempts'] == 0 and status['outside'] == .15
                evidence.append(status.copy())
                app.start_button.invoke()
                stage += 1
            elif stage == 4 and status.get('state') == 'finished':
                assert status['outcome'] == 'viewpoint_budget' and status['attempts'] == 3
                evidence.append(status.copy())
                (args.output / 'controls.json').write_text(json.dumps(evidence, indent=2))
                capture(args.output, os.environ.get('GZ_PARTITION', ''),
                        dashboard_window=root.winfo_id())
                app.close()
                return
        except Exception as error:
            failures.append(error)
            app.close()
            return
        root.after(80, check)

    root.after(180, check)
    try:
        root.mainloop()
        if failures:
            raise failures[0]
        assert stage == 4 and len(evidence) == 4
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
