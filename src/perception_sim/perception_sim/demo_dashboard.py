"""Local Tk classroom dashboard. Only scenario launch receives the simulated target."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


SCENARIOS = {
    'Coffee table · moving demonstration': 'table',
    'Open floor': 'floor',
    'Under sofa': 'under_sofa',
    'Behind refrigerator': 'behind',
    'Absent target': 'none',
}
POLICIES = {'Bayesian next-best view': 'nbv', 'Nearest unvisited': 'nearest', 'Fixed route': 'fixed'}
OUTCOMES = {
    'viewpoint_budget': 'View budget reached',
    'simulation_time_budget': 'Simulation time limit reached',
    'time_budget': 'Wall-clock time limit reached',
    'no_reachable_view': 'No reachable viewpoint',
}

FIELDS = (
    ('elapsed_sim_s', 'SIMULATION TIME', 's', 1),
    ('estimated_travel_m', 'ESTIMATED TRAVEL', 'm', 2),
    ('attempts', 'OBSERVATION ATTEMPTS', '', 0),
    ('viewpoint', 'SELECTED VIEWPOINT', '', 0),
    ('expected_detection', 'EXPECTED DETECTION', '%', 1),
    ('utility', 'VIEWPOINT UTILITY', '', 4),
    ('entropy', 'BELIEF ENTROPY', 'nats', 3),
    ('decision_ms', 'DECISION LATENCY', 'ms', 1),
    ('last_observation', 'LAST OBSERVATION', '', 0),
)


def display_value(key, value, unit, digits):
    if value is None:
        return '—'
    if key == 'viewpoint':
        return f'{value[0]:.2f}, {value[1]:.2f} m · {math.degrees(value[2]):.0f}°'
    if isinstance(value, str):
        return value.replace('_', ' ').capitalize()
    if unit == '%':
        return f'{100 * value:.{digits}f}%'
    return f'{value:.{digits}f} {unit}'.strip()


class Dashboard:
    def __init__(self, root, node, directory, headless=False):
        self.root, self.node = root, node
        self.directory, self.headless = directory, headless
        self.process = self.trace = self.stop_started = None
        self.stop_signal_sent = False
        self.start_requested = self.close_requested = False
        self.restart_requested = False
        self.awaiting = None
        self.status = {}
        self.camera_ready = False
        self.trial = 0
        self.start_client = node.create_client(Trigger, '/active_search/start')
        self.cancel_client = node.create_client(Trigger, '/active_search/cancel')
        node.create_subscription(String, '/active_search/status', self.receive,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(String, '/target/status', self.receive_camera, 10)
        self.scenario = tk.StringVar(value=next(iter(SCENARIOS)))
        self.policy = tk.StringVar(value=next(iter(POLICIES)))
        self.budget = tk.StringVar(value='7')
        self.live = tk.BooleanVar(value=True)
        self.state = tk.StringVar(value='Ready to launch')
        self.outcome = tk.StringVar(value='—')
        self.message = tk.StringVar()
        self.values = {key: tk.StringVar(value='—') for key, _, _, _ in FIELDS}
        self.controls = []
        self.build()
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(65, self.poll)

    def build(self):
        root = self.root
        root.title('Residential Object Search · Operator')
        root.geometry('850x570')
        root.minsize(780, 530)
        root.configure(background='#111827')
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('.', font=('DejaVu Sans', 10))
        style.configure('Shell.TFrame', background='#111827')
        style.configure('Card.TFrame', background='#202c40')
        style.configure('Hero.TLabel', background='#111827', foreground='#f1f5ff',
                        font=('DejaVu Sans', 25, 'bold'))
        style.configure('Body.TLabel', background='#111827', foreground='#b9c9df')
        style.configure('Tag.TLabel', background='#202c40', foreground='#a2b8d0',
                        font=('DejaVu Sans', 9, 'bold'))
        style.configure('Value.TLabel', background='#202c40', foreground='#f5f8fd',
                        font=('DejaVu Sans', 13, 'bold'))
        style.configure('Primary.TButton', background='#147d72', foreground='#ffffff',
                        font=('DejaVu Sans', 10, 'bold'))
        style.map('Primary.TButton', background=[('active', '#189887')])
        style.configure('Shell.TCheckbutton', background='#111827', foreground='#e4edfb')

        shell = ttk.Frame(root, padding=22, style='Shell.TFrame')
        shell.pack(fill='both', expand=True)
        ttk.Label(shell, text='Residential Object Search', style='Hero.TLabel').pack(anchor='w')
        row = ttk.Frame(shell, style='Shell.TFrame')
        row.pack(fill='x', pady=(16, 9))
        for column, (name, variable, options, width) in enumerate((
            ('Target scenario', self.scenario, SCENARIOS, 34),
            ('Search policy', self.policy, POLICIES, 25),
            ('View budget', self.budget, tuple(map(str, (3, 4, 6, 7, 8, 12, 20))), 8),
        )):
            ttk.Label(row, text=name, style='Body.TLabel').grid(row=0, column=column, sticky='w')
            box = ttk.Combobox(row, textvariable=variable, values=list(options),
                               width=width, state='readonly')
            box.grid(row=1, column=column, sticky='ew', padx=(0, 12), pady=(4, 0))
            self.controls.append(box)
        switch = ttk.Checkbutton(shell, text='Live LiDAR in viewpoint scoring', variable=self.live,
                                 style='Shell.TCheckbutton')
        switch.pack(anchor='w', pady=(0, 9))
        self.controls.append(switch)

        actions = ttk.Frame(shell, style='Shell.TFrame')
        actions.pack(fill='x', pady=(0, 12))
        self.start_button = ttk.Button(actions, text='Start Search', command=self.start,
                                       style='Primary.TButton')
        self.cancel_button = ttk.Button(actions, text='Cancel Search', command=self.cancel)
        self.restart_button = ttk.Button(actions, text='Restart Trial', command=self.restart)
        for button in (self.start_button, self.cancel_button, self.restart_button):
            button.pack(side='left', padx=(0, 8))
        self.cancel_button.state(['disabled'])
        ttk.Label(actions, textvariable=self.state, style='Body.TLabel').pack(side='right')

        grid = ttk.Frame(shell, style='Shell.TFrame')
        grid.pack(fill='x')
        for i, (key, label, _, _) in enumerate(FIELDS):
            grid.columnconfigure(i % 3, weight=1, uniform='metrics')
            card = ttk.Frame(grid, padding=(11, 10), style='Card.TFrame')
            card.grid(row=i // 3, column=i % 3, padx=4, pady=4, sticky='nsew')
            ttk.Label(card, text=label, style='Tag.TLabel').pack(anchor='w')
            ttk.Label(card, textvariable=self.values[key], style='Value.TLabel').pack(anchor='w')
        ttk.Label(shell, textvariable=self.outcome, style='Hero.TLabel',
                  font=('DejaVu Sans', 14, 'bold')).pack(anchor='w', pady=(11, 2))
        ttk.Label(shell, textvariable=self.message, style='Body.TLabel',
                  wraplength=750).pack(anchor='w')
        ttk.Label(shell,
                  text='RViz  ·  Mint LiDAR   Amber floor belief / violet elevated belief   '
                       'Orange next view   Blue trajectory   Pink confirmed position',
                  style='Body.TLabel', wraplength=750).pack(side='bottom', anchor='w', pady=(10, 0))

    def receive(self, message):
        status = json.loads(message.data)
        if self.trace is not None and status.get('log') == str(self.trace):
            self.status = status

    def receive_camera(self, message):
        reading = json.loads(message.data)
        self.camera_ready = reading.get('state') in ('negative', 'detected')

    def launch(self, autostart):
        self.trial += 1
        self.trace = self.directory / f'trial-{self.trial:03d}.jsonl'
        visible = str(not self.headless).lower()
        cmd = ['ros2', 'launch', 'perception_sim', 'residential_active_search.launch.py',
               f'target:={SCENARIOS[self.scenario.get()]}', f'policy:={POLICIES[self.policy.get()]}',
               f'max_views:={self.budget.get()}', f'live_constraints:={str(self.live.get()).lower()}',
               f'gui:={visible}', f'rviz:={visible}', 'presentation:=true', 'sim_seconds:=75.0',
               'autostart:=false', f'decision_log:={self.trace}']
        self.status = {}
        self.camera_ready = False
        self.start_requested = autostart
        self.start_deadline = time.monotonic() + 45.
        env = os.environ | {'GZ_PARTITION': f'phase5_dashboard_{os.getpid()}_{self.trial}'}
        with self.trace.with_suffix('.log').open('x') as output:
            self.process = subprocess.Popen(cmd, env=env, stdout=output, stderr=subprocess.STDOUT,
                                            start_new_session=True)
        self.message.set(str(self.trace))

    def start(self):
        if self.process is None:
            self.launch(True)
        elif self.status.get('state') == 'idle':
            self.start_requested = True
            self.start_deadline = time.monotonic() + 45.

    def cancel(self):
        self.start_requested = False
        if self.cancel_client.service_is_ready():
            self.awaiting = self.cancel_client.call_async(Trigger.Request())

    def stop(self):
        self.cancel()
        if self.process is not None and self.process.poll() is None:
            self.stop_started = time.monotonic()
            self.stop_signal_sent = False

    def restart(self):
        if self.stop_started is not None:
            return
        if self.process is None or self.process.poll() is not None:
            self.launch(False)
            return
        self.restart_requested = True
        self.stop()

    def close(self):
        self.close_requested = True
        self.restart_requested = False
        self.stop()

    def poll(self):
        rclpy.spin_once(self.node, timeout_sec=0.)
        self.update_process()
        if self.close_requested and (self.process is None or self.process.poll() is not None):
            self.root.destroy()
            return
        if (self.start_requested and self.camera_ready and self.status.get('state') == 'idle'
                and self.start_client.service_is_ready()):
            self.awaiting = self.start_client.call_async(Trigger.Request())
            self.start_requested = False
        if self.start_requested and time.monotonic() >= self.start_deadline:
            self.start_requested = False
            self.message.set('Simulator startup timed out. Restart Trial to retry.')
        if self.awaiting is not None and self.awaiting.done():
            response = self.awaiting.result()
            if response is not None:
                self.message.set(response.message or str(self.trace))
            self.awaiting = None
        self.render()
        self.root.after(65, self.poll)

    def update_process(self):
        if self.process is None:
            return
        if self.process.poll() is None:
            if self.stop_started is not None:
                elapsed = time.monotonic() - self.stop_started
                settled = self.status.get('state') in (None, 'idle', 'finished')
                if not self.stop_signal_sent and (settled or elapsed >= 4.):
                    self.process.send_signal(signal.SIGINT)
                    self.stop_signal_sent = True
                elif elapsed > 17.:
                    try:
                        os.killpg(self.process.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
            return
        if self.stop_started is not None:
            try:
                os.killpg(self.process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            self.stop_started = None
        if self.restart_requested:
            self.restart_requested = False
            self.launch(False)
        elif not self.status:
            self.start_requested = False
            self.message.set(f'Simulator exited. See {self.trace.with_suffix(".log")}.')

    def render(self):
        state = self.status.get('state')
        running = self.process is not None and self.process.poll() is None
        self.state.set('Restarting simulator…' if self.stop_started is not None else
                       display_value('', state, '', 0) if state else
                       'Launching simulator…' if running else 'Ready to launch')
        terminal = self.status.get('outcome')
        self.outcome.set(OUTCOMES.get(terminal, display_value('', terminal or None, '', 0)))
        if state == 'finished' and self.trace is not None:
            self.message.set(f'Trial log  {self.trace.name}')
        for key, _, unit, digits in FIELDS:
            self.values[key].set(display_value(key, self.status.get(key), unit, digits))
        allow_start = ((not running and not self.status) or (state == 'idle' and running))
        self.start_button.state(['!disabled' if allow_start and not self.start_requested else 'disabled'])
        self.cancel_button.state(['!disabled' if running and state not in (None, 'idle', 'finished', 'stopping')
                                  else 'disabled'])
        for control in self.controls:
            control.state(['disabled' if running and state != 'finished' else '!disabled'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--logs', type=Path)
    parser.add_argument('--headless', action='store_true', help='Hide Gazebo and RViz only')
    args = parser.parse_args()
    for key, value in (('ROS_DOMAIN_ID', '164'), ('LIBGL_ALWAYS_SOFTWARE', '1'),
                       ('GALLIUM_DRIVER', 'llvmpipe'), ('QT_QPA_PLATFORM', 'xcb')):
        os.environ.setdefault(key, value)
    directory = args.logs.resolve() if args.logs else Path(tempfile.mkdtemp(prefix='phase5-dashboard-'))
    if args.logs:
        directory.mkdir(parents=True)
    root = tk.Tk()
    rclpy.init(args=[])
    node = rclpy.create_node('phase5_dashboard')
    try:
        app = Dashboard(root, node, directory, args.headless)
        signal.signal(signal.SIGINT, lambda *_: root.after(0, app.close))
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
