"""Classroom launcher and dashboard. Restart creates a fresh simulator and ROS graph."""
import json
import os
import signal
import subprocess
import sys
import time
import tkinter as tk

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Dashboard:
    def __init__(self, root, options):
        self.root = root
        self.command = ['ros2', 'launch', 'active_lidar_search', 'search.launch.py',
                        'layout:=presentation', 'target:=3.2,0.35', *options,
                        'presentation:=true']
        self.node = rclpy.create_node('search_dashboard')
        self.client = self.node.create_client(Trigger, '/search/start')
        self.node.create_service(Trigger, '/search/restart', self.request_restart)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, '/search/demo_status', self.render, qos)
        self.process = self.stop_deadline = self.start_request = None
        self.restarting = self.closing = False
        self.state = tk.StringVar(value='Opening simulation')
        self.metrics = tk.StringVar(value='00:00  •  0 viewpoints reached')
        self.result = tk.StringVar(value='Awaiting start')
        root.title('Active LiDAR Search')
        root.configure(bg='#101b2e')
        root.geometry('490x230+32+52')
        root.minsize(470, 220)
        root.protocol('WM_DELETE_WINDOW', self.close)

        content = tk.Frame(root, bg='#101b2e', padx=19, pady=14)
        content.pack(fill='both', expand=True)
        for variable, size, color in [(self.state, 19, '#eff7ff'),
                                      (self.metrics, 14, '#81e3ff'),
                                      (self.result, 12, '#d8e4f3')]:
            tk.Label(content, textvariable=variable, font=('Sans', size), bg='#101b2e',
                     fg=color, anchor='w', justify='left', wraplength=444).pack(
                         fill='x', pady=(0, 7))
        controls = tk.Frame(content, bg='#101b2e')
        controls.pack(fill='x', pady=(8, 0))
        self.start_button = tk.Button(controls, text='Start search', command=self.start,
                                      font=('Sans', 11, 'bold'), bg='#69dbed', fg='#072232',
                                      padx=12, disabledforeground='#415466')
        self.start_button.pack(side='left', padx=(0, 10))
        self.restart_button = tk.Button(controls, text='Restart trial', command=self.restart,
                                        font=('Sans', 11), bg='#263b54', fg='#eef7ff', padx=12)
        self.restart_button.pack(side='left')
        self.launch()
        self.poll()

    def launch(self):
        self.start_request = None
        self.state.set('Opening simulation')
        self.metrics.set('00:00  •  0 viewpoints reached')
        self.result.set('Awaiting start')
        self.start_button.configure(state='disabled')
        self.restart_button.configure(state='normal')
        self.process = subprocess.Popen(self.command, start_new_session=True)

    def render(self, message):
        if self.restarting or self.closing:
            return
        status = json.loads(message.data)
        minutes, seconds = divmod(int(status['elapsed']), 60)
        count = status['viewpoints']
        self.state.set(status['state'])
        self.metrics.set(f'{minutes:02d}:{seconds:02d}  •  {count} viewpoints reached')
        self.result.set(status['result'])
        ready = status['ready'] and self.client.service_is_ready() and self.start_request is None
        self.start_button.configure(state='normal' if ready else 'disabled')

    def start(self):
        if self.client.service_is_ready() and self.start_request is None:
            self.start_button.configure(state='disabled')
            self.start_request = self.client.call_async(Trigger.Request())

    def stop(self):
        self.start_button.configure(state='disabled')
        self.restart_button.configure(state='disabled')
        if self.process.poll() is None:
            try:
                os.killpg(self.process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            self.stop_deadline = time.monotonic() + 8

    def restart(self):
        if self.restarting or self.closing:
            return
        self.restarting = True
        self.state.set('Restarting simulation')
        self.stop()

    def request_restart(self, _request, response):
        response.success = not self.restarting and not self.closing
        if response.success:
            self.restart()
            response.message = 'Restarting the simulation. The next trial will wait for Start.'
        else:
            response.message = 'The simulator is already stopping.'
        return response

    def close(self):
        self.closing = True
        self.stop()

    def poll(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.start_request is not None and self.start_request.done():
            response = self.start_request.result()
            self.start_request = None
            if not response.success:
                self.result.set(response.message)
        if self.process.poll() is not None:
            if self.closing:
                self.root.destroy()
                return
            if self.restarting:
                self.restarting = False
                self.launch()
            else:
                self.state.set('Simulation closed')
                self.start_button.configure(state='disabled')
        elif (self.restarting or self.closing) and time.monotonic() > self.stop_deadline:
            try:
                os.killpg(self.process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            self.stop_deadline = time.monotonic() + 3
        self.root.after(60, self.poll)


def main():
    options = sys.argv[1:]
    if any(option in ('-h', '--help') for option in options):
        print('ros2 run active_lidar_search demo [demo_speed:=0.55] [demo_hold:=1.5] '
              '[layout:=presentation] [target:=3.2,0.35] [seed:=7]')
        return
    os.environ.setdefault('ROS_DOMAIN_ID', '39')
    os.environ.setdefault('GZ_PARTITION', 'active_lidar_presentation')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    root = tk.Tk()
    dashboard = Dashboard(root, options)
    signal.signal(signal.SIGINT, lambda *_: dashboard.close())
    signal.signal(signal.SIGTERM, lambda *_: dashboard.close())
    try:
        root.mainloop()
    finally:
        dashboard.node.destroy_node()
        rclpy.try_shutdown()
