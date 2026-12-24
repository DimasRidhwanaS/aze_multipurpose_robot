#!/usr/bin/env python3
"""Drive window: hold keys to drive the robot (Gazebo, MuJoCo or the real robot).

    ros2 run aze_teleop drive.py              (or main.launch.py keyboard:=true)

  W / Up      forward          A / Left    turn left
  S / Down    backward         D / Right   turn right
  Space       stop now         (keys combine: W + A = forward while turning left)
  J           jump             (balance controller, MuJoCo: only while standing)
  F           backflip         (same)
Let go and it stops (at the robot's own acceleration limit). The window must have the focus:
its border turns grey when it doesn't, click it to drive again.

Publishes geometry_msgs/TwistStamped on /cmd_vel_teleop at 20 Hz while driving, and zeros for
0.5 s after you let go, then nothing, so Nav2 gets the robot back (twist_mux in aze_teleop).
"""
import argparse

import rclpy
import tkinter as tk
from geometry_msgs.msg import TwistStamped
from std_srvs.srv import Trigger
from tkinter import ttk

KEYS = {   # keysym -> (forward, turn)
    'w': (1, 0), 'Up': (1, 0), 's': (-1, 0), 'Down': (-1, 0),
    'a': (0, 1), 'Left': (0, 1), 'd': (0, -1), 'Right': (0, -1),
}
RATE = 20.0          # Hz
STOP_FOR = 0.5       # s of zeros after letting go
RELEASE_DELAY = 60   # ms: X11 key repeat sends release+press pairs while a key is held


class Drive:
    def __init__(self, topic, speed, turn):
        rclpy.init()
        self.node = rclpy.create_node('drive_window')
        self.pub = self.node.create_publisher(TwistStamped, topic, 10)
        self.jump_cli = self.node.create_client(Trigger, '/balance_controller/jump')
        self.flip_cli = self.node.create_client(Trigger, '/balance_controller/flip')
        self.held, self.release_jobs = set(), {}
        self.stop_ticks = 0

        self.root = tk.Tk()
        self.root.title('Drive')
        self.frame = tk.Frame(self.root, highlightthickness=4, highlightbackground='#888', padx=10, pady=8)
        self.frame.pack(fill='both', expand=True)
        ttk.Label(self.frame, text='Hold W A S D or the arrow keys.  Space = stop.  J = jump.  F = flip.',
                  font=('TkDefaultFont', 11, 'bold')).grid(row=0, column=0, columnspan=3, sticky='w')
        self.speed = tk.DoubleVar(value=speed)
        self.turn = tk.DoubleVar(value=turn)
        for row, (label, var, lo, hi, unit) in enumerate((('top speed', self.speed, 0.05, 1.0, 'm/s'),
                                                           ('turn rate', self.turn, 0.1, 3.0, 'rad/s')), start=1):
            ttk.Label(self.frame, text=label, width=10).grid(row=row, column=0, sticky='w', pady=2)
            ttk.Scale(self.frame, from_=lo, to=hi, variable=var, length=240).grid(row=row, column=1, padx=6)
            value = ttk.Label(self.frame, width=10)
            value.grid(row=row, column=2, sticky='w')
            var.trace_add('write', lambda *_, v=var, l=value, u=unit: l.configure(text=f'{v.get():.2f} {u}'))
            value.configure(text=f'{var.get():.2f} {unit}')
        self.cmd = ttk.Label(self.frame, text='', font=('TkFixedFont', 11))
        self.cmd.grid(row=3, column=0, columnspan=3, sticky='w', pady=(8, 0))
        ttk.Label(self.frame, text=f'-> {topic}   (limits: the robot caps speed and turn rate itself)',
                  foreground='#666').grid(row=4, column=0, columnspan=3, sticky='w')

        self.root.bind('<KeyPress>', self.press)
        self.root.bind('<KeyRelease>', self.release)
        self.root.bind('<FocusIn>', lambda _: self.frame.configure(highlightbackground='#2a7'))
        self.root.bind('<FocusOut>', self.lost_focus)
        self.root.after(int(1000 / RATE), self.tick)
        self.root.focus_force()

    # ---------- keys ----------
    def key(self, event):
        k = event.keysym
        return k.lower() if len(k) == 1 else k

    def press(self, event):
        k = self.key(event)
        if k in ('j', 'f'):
            cli = self.jump_cli if k == 'j' else self.flip_cli
            if cli.service_is_ready():
                cli.call_async(Trigger.Request())
                self.cmd.configure(text='jump!' if k == 'j' else 'flip!')
            else:
                self.cmd.configure(text='no jump here (needs the balance controller, MuJoCo)')
            return
        if k == 'space':
            self.held.clear()
            self.stop_ticks = int(STOP_FOR * RATE)
            return
        if k in KEYS:
            job = self.release_jobs.pop(k, None)
            if job:                               # key repeat: it was never really let go
                self.root.after_cancel(job)
            self.held.add(k)

    def release(self, event):
        k = self.key(event)
        if k in KEYS:
            self.release_jobs[k] = self.root.after(RELEASE_DELAY, lambda: self.let_go(k))

    def let_go(self, k):
        self.release_jobs.pop(k, None)
        self.held.discard(k)
        if not self.held:
            self.stop_ticks = int(STOP_FOR * RATE)

    def lost_focus(self, _):
        self.frame.configure(highlightbackground='#888')
        if self.held:
            self.held.clear()
            self.stop_ticks = int(STOP_FOR * RATE)

    # ---------- sending ----------
    def tick(self):
        fwd = sum(KEYS[k][0] for k in self.held)
        rot = sum(KEYS[k][1] for k in self.held)
        fwd, rot = max(-1, min(1, fwd)), max(-1, min(1, rot))
        v, w = fwd * self.speed.get(), rot * self.turn.get()
        if self.held:
            self.send(v, w)
            self.cmd.configure(text=f'driving  {v:+.2f} m/s   {w:+.2f} rad/s')
        elif self.stop_ticks > 0:
            self.stop_ticks -= 1
            self.send(0.0, 0.0)
            self.cmd.configure(text='stopping')
        else:
            self.cmd.configure(text='idle (not sending: Nav2 may drive)')
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.root.after(int(1000 / RATE), self.tick)

    def send(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.twist.linear.x, m.twist.angular.z = v, w
        self.pub.publish(m)

    def run(self):
        try:
            self.root.mainloop()
        finally:
            self.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/cmd_vel_teleop')
    ap.add_argument('--speed', type=float, default=0.3, help='m/s at start')
    ap.add_argument('--turn', type=float, default=1.0, help='rad/s at start')
    args, _ = ap.parse_known_args()
    Drive(args.topic, args.speed, args.turn).run()


if __name__ == '__main__':
    main()
