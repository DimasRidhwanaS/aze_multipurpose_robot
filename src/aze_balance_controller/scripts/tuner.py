#!/usr/bin/env python3
"""Slider window for the balance controller's gains: move a slider, the robot uses it at once.

    ros2 run aze_balance_controller tuner.py            (also opened by tune.launch.py)

Every live parameter of /balance_controller gets a slider (range from the controller) and a box
to type an exact value, grouped Tilt / Speed / Yaw / Limits / Legs. Refused values (outside the
range, or failing the controller's checks) are shown in red with the reason, and the slider
jumps back.
  Power on / Power off   the robot's power switch (/balance_controller/power)
  Jump       jump from standing (/balance_controller/jump); the state line shows how high
  Flip       backflip from standing (/balance_controller/flip); the state line shows the turn
  Restart    back to how a launch starts: wheels off, legs folded, resting on its pegs, off
             (/balance_controller/park, then start_low.py puts it back on the floor). Gains stay.
  Reset      puts every gain back to what it was when the window opened
  Copy YAML  copies the current gains as YAML, ready to paste into hardware.yaml
The line at the top shows the controller's state (OFF, BALANCING, FALLEN, ...).
"""
import subprocess

import rclpy
import tkinter as tk
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParameters
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tkinter import ttk

CTRL = '/balance_controller'
GROUPS = [   # (title, name prefix or exact names)
    ('Tilt (tune first)', ['.tilt.']),
    ('Speed', ['.speed.']),
    ('Yaw (turning)', ['.yaw.']),
    ('Limits', ['max_wheel_torque', 'max_speed', 'max_yaw_rate', 'max_accel', 'cmd_vel_timeout',
                'fall_angle', 'rearm_angle', 'rearm_rate', 'rearm_time']),
    ('Legs', ['legs.']),
    ('Jump', ['jump.']),
    ('Backflip', ['flip.']),
    ('Lifted', ['lift.']),
]


class Ros:
    """Parameter calls to the controller, from the Tk thread (spins its own node)."""

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('balance_slider_tuner')
        self.cli = {t: self.node.create_client(t, f'{CTRL}/{n}') for t, n in
                    ((ListParameters, 'list_parameters'), (DescribeParameters, 'describe_parameters'),
                     (GetParameters, 'get_parameters'), (SetParameters, 'set_parameters'),
                     (SetBool, 'power'), (Trigger, 'park'))}
        self.jump_cli = self.node.create_client(Trigger, f'{CTRL}/jump')
        self.flip_cli = self.node.create_client(Trigger, f'{CTRL}/flip')
        self.state = ''
        self.node.create_subscription(String, f'{CTRL}/state', self.on_state,
                                      QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_state(self, msg):
        self.state = msg.data

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def call(self, srv, req, timeout=3.0):
        cli = self.cli[srv]
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result()

    def sliders(self):
        """[(name, value, lo, hi, description)] for every double parameter with a range."""
        names = self.call(ListParameters, ListParameters.Request())
        if names is None:
            return None
        names = names.result.names
        desc = self.call(DescribeParameters, DescribeParameters.Request(names=names))
        vals = self.call(GetParameters, GetParameters.Request(names=names))
        out = []
        for n, d, v in zip(names, desc.descriptors, vals.values):
            if v.type == ParameterType.PARAMETER_DOUBLE and d.floating_point_range:
                r = d.floating_point_range[0]
                out.append((n, v.double_value, r.from_value, r.to_value, d.description))
        return out

    def set(self, name, value):
        """'' if accepted, else the reason."""
        p = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))
        res = self.call(SetParameters, SetParameters.Request(parameters=[p]))
        if res is None:
            return 'controller not answering'
        r = res.results[0]
        return '' if r.successful else (r.reason or 'refused')


class Row:
    def __init__(self, app, parent, row, name, value, lo, hi, description):
        self.app, self.name, self.lo, self.hi = app, name, lo, hi
        self.start = self.value = value
        short = name.split('.', 1)[1] if name.count('.') >= 2 else name
        ttk.Label(parent, text=short, width=16).grid(row=row, column=0, sticky='w', padx=(6, 2))
        self.var = tk.DoubleVar(value=value)
        self.scale = ttk.Scale(parent, from_=lo, to=hi, variable=self.var, length=320,
                               command=lambda _=None: self.on_drag())
        self.scale.grid(row=row, column=1, padx=4)
        self.scale.bind('<ButtonRelease-1>', lambda _: self.send())
        self.entry = ttk.Entry(parent, width=9)
        self.entry.grid(row=row, column=2, padx=4)
        self.entry.bind('<Return>', lambda _: self.typed())
        self.entry.bind('<FocusOut>', lambda _: self.show(self.value))
        ttk.Label(parent, text=f'{lo:g} .. {hi:g}   {description}', foreground='#666').grid(
            row=row, column=3, sticky='w', padx=4)
        self.show(value)
        self.pending = None

    def show(self, v):
        self.var.set(v)
        self.entry.delete(0, 'end')
        self.entry.insert(0, f'{v:.4g}')

    def on_drag(self):
        v = self.var.get()
        self.entry.delete(0, 'end')
        self.entry.insert(0, f'{v:.4g}')
        # send while dragging too, but at most every 150 ms
        if self.pending is None:
            self.pending = self.app.root.after(150, self.send)

    def typed(self):
        try:
            v = float(self.entry.get())
        except ValueError:
            self.app.status(f'{self.name}: not a number', error=True)
            self.show(self.value)
            return
        self.var.set(v)
        self.send()

    def send(self):
        if self.pending is not None:
            self.app.root.after_cancel(self.pending)
            self.pending = None
        v = round(self.var.get(), 4)
        if v == self.value:
            return
        why = self.app.ros.set(self.name, v)
        if why:
            self.app.status(f'{self.name} = {v:g} refused: {why}', error=True)
            self.show(self.value)
        else:
            self.value = v
            self.show(v)
            self.app.status(f'{self.name} = {v:g}')


class App:
    def __init__(self):
        self.ros = Ros()
        self.root = tk.Tk()
        self.root.title('Balance tuner')
        self.rows = []
        self.state = ttk.Label(self.root, text='state: ?', font=('TkDefaultFont', 11, 'bold'))
        self.state.pack(side='top', fill='x', padx=8, pady=(6, 0))
        self.msg = ttk.Label(self.root, text='Connecting to /balance_controller ...')
        self.msg.pack(side='bottom', fill='x', padx=8, pady=6)
        self.root.after(100, self.connect)
        self.root.after(200, self.poll)

    def poll(self):
        self.ros.spin()
        st = self.ros.state or '?'
        if 'landed' in st:
            self.last_jump = st.split(': ', 2)[-1] if 'flip' not in st else 'flip ' + st.split('flip: ', 1)[-1]
        if getattr(self, 'last_jump', ''):
            st += f'     (last jump: {self.last_jump})'
        colour = '#060' if st.startswith('BALANCING') else '#c00' if st.startswith('FALLEN') else '#333'
        self.state.configure(text=f'state: {st}', foreground=colour)
        self.root.after(100, self.poll)

    def power(self, on):
        res = self.ros.call(SetBool, SetBool.Request(data=on))
        self.status(res.message if res else 'controller not answering', error=res is None)

    def jump(self, flip=False):
        cli = self.ros.flip_cli if flip else self.ros.jump_cli
        if not cli.wait_for_service(timeout_sec=2.0):
            self.status('controller not answering', error=True)
            return
        cli.call_async(Trigger.Request())
        self.status('Flip!' if flip else 'Jump!')

    def restart(self):
        res = self.ros.call(Trigger, Trigger.Request())
        if res is None:
            self.status('controller not answering', error=True)
            return
        self.status('Restarting: legs folding, then back on the floor ...')
        # give the legs time to fold, then put the robot upright on the floor (as at launch)
        self.root.after(1500, lambda: subprocess.Popen(['ros2', 'run', 'aze_simulator', 'start_low.py']))

    def status(self, text, error=False):
        self.msg.configure(text=text, foreground='#c00' if error else '#060')

    def connect(self):
        params = self.ros.sliders()
        if params is None:
            self.status('Waiting for /balance_controller (is MuJoCo running with balance:=true?) ...', error=True)
            self.root.after(2000, self.connect)
            return
        # buttons first, at the bottom, so they always stay visible; sliders scroll above them
        buttons = ttk.Frame(self.root)
        buttons.pack(side='bottom', fill='x', padx=8, pady=(0, 2))
        area = ttk.Frame(self.root)
        area.pack(side='top', fill='both', expand=True, padx=6, pady=6)
        canvas = tk.Canvas(area, highlightthickness=0)
        bar = ttk.Scrollbar(area, orient='vertical', command=canvas.yview)
        canvas.configure(yscrollcommand=bar.set)
        bar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        body = ttk.Frame(canvas)
        inner = canvas.create_window((0, 0), window=body, anchor='nw')
        body.bind('<Configure>', lambda _: canvas.configure(scrollregion=canvas.bbox('all'), width=body.winfo_reqwidth()))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(inner, width=max(e.width, body.winfo_reqwidth())))

        def wheel(event):
            if body.winfo_reqheight() <= canvas.winfo_height():
                return
            step = -1 if (event.num == 4 or getattr(event, 'delta', 0) > 0) else 1
            canvas.yview_scroll(step * 3, 'units')
        for seq in ('<Button-4>', '<Button-5>', '<MouseWheel>'):
            self.root.bind_all(seq, wheel)
        used = set()
        for title, keys in GROUPS:
            mine = [p for p in params if p[0] not in used and
                    any((k in p[0]) if k.startswith('.') else (p[0] == k or (k.endswith('.') and p[0].startswith(k)))
                        for k in keys)]
            if not mine:
                continue
            box = ttk.LabelFrame(body, text=title)
            box.pack(fill='x', pady=4)
            for i, p in enumerate(sorted(mine)):
                self.rows.append(Row(self, box, i, *p))
                used.add(p[0])
        ttk.Button(buttons, text='Power on', command=lambda: self.power(True)).pack(side='left')
        ttk.Button(buttons, text='Power off', command=lambda: self.power(False)).pack(side='left', padx=6)
        ttk.Button(buttons, text='Restart', command=self.restart).pack(side='left')
        ttk.Button(buttons, text='Jump', command=self.jump).pack(side='left', padx=6)
        ttk.Button(buttons, text='Flip', command=lambda: self.jump(flip=True)).pack(side='left')
        ttk.Separator(buttons, orient='vertical').pack(side='left', fill='y', padx=10)
        ttk.Button(buttons, text='Reset gains', command=self.reset).pack(side='left')
        ttk.Button(buttons, text='Copy YAML', command=self.copy_yaml).pack(side='left', padx=6)
        ttk.Label(buttons, text='Not saved on relaunch: copy the good values into hardware.yaml',
                  foreground='#666').pack(side='left', padx=8)
        # window: as tall as the content, but never taller than the screen
        self.root.update_idletasks()
        h = min(body.winfo_reqheight() + 150, self.root.winfo_screenheight() - 120)
        self.root.geometry(f'{body.winfo_reqwidth() + 40}x{h}')
        self.status('Connected. Drag a slider or type a value and press Enter. Mouse wheel scrolls.')

    def reset(self):
        for r in self.rows:
            r.var.set(r.start)
            r.send()
        self.status('Gains reset to the values at start')

    def copy_yaml(self):
        lines, tree = [], {}
        for r in self.rows:
            node = tree
            parts = r.name.split('.')
            for p in parts[:-1]:
                node = node.setdefault(p, {})
            node[parts[-1]] = r.value

        def emit(d, indent):
            for k, v in d.items():
                if isinstance(v, dict):
                    lines.append(' ' * indent + f'{k}:')
                    emit(v, indent + 2)
                else:
                    lines.append(' ' * indent + f'{k}: {float(v)!r}')
        emit(tree, 4)
        text = '\n'.join(lines)
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        print(text, flush=True)
        self.status('Copied (also printed in the terminal): paste under balance_controller: ros__parameters:')

    def run(self):
        self.root.mainloop()
        self.ros.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    App().run()
