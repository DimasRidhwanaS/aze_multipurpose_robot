#!/usr/bin/env python3
"""Live plot of the balance controller in one window: tilt, speed and wheel torque, stacked.

    ros2 run aze_balance_controller plot.py              (also opened by tune.launch.py)
    ros2 run aze_balance_controller plot.py --window 20  # seconds shown

  tilt    pitch and pitch target (deg, + = nose down). Tilt loop: pitch should follow the target
  speed   measured speed and the (ramped) speed command (m/s). Speed loop
  torque  left and right wheel torque (N m); dashed = max_wheel_torque. Flat on it = at the limit
From ~/debug: [pitch, pitch_target, speed, speed_cmd, yaw_rate, yaw_cmd, left_torque, right_torque, bend].
"""
import argparse
import collections
import math
import time

import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt  # noqa: E402
import rclpy  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

TOPIC = '/balance_controller/debug'
PANELS = [   # (title, unit, [(index, label, scale)])
    ('tilt', 'deg', [(0, 'pitch', 180 / math.pi), (1, 'target', 180 / math.pi)]),
    ('speed', 'm/s', [(2, 'speed', 1.0), (3, 'command', 1.0)]),
    ('wheel torque', 'N m', [(6, 'left', 1.0), (7, 'right', 1.0)]),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--window', type=float, default=10.0, help='seconds shown')
    ap.add_argument('--max-torque', type=float, default=0.8, help='N m, dashed limit lines')
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = rclpy.create_node('balance_plot')
    data = collections.deque(maxlen=int(args.window * 60))
    node.create_subscription(Float64MultiArray, TOPIC, lambda m: data.append((time.monotonic(), list(m.data))), 50)

    fig, axes = plt.subplots(len(PANELS), 1, sharex=True, figsize=(9, 7))
    fig.canvas.manager.set_window_title('Balance plot')
    lines = []
    for ax, (title, unit, series) in zip(axes, PANELS):
        for idx, label, scale in series:
            line, = ax.plot([], [], label=label)
            lines.append((line, idx, scale, ax))
        ax.set_ylabel(f'{title} ({unit})')
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper left', fontsize=8)
    for y in (args.max_torque, -args.max_torque):
        axes[2].axhline(y, color='grey', linestyle='--', linewidth=0.8)
    axes[-1].set_xlabel('s')
    fig.tight_layout()
    plt.show(block=False)

    try:
        while plt.fignum_exists(fig.number):
            for _ in range(20):          # take in everything that arrived (50 Hz)
                rclpy.spin_once(node, timeout_sec=0.0)
            if data:
                now = time.monotonic()
                t = [ts - now for ts, _ in data]
                for line, idx, scale, _ in lines:
                    line.set_data(t, [d[idx] * scale for _, d in data])
                for ax in axes:
                    ax.relim()
                    ax.autoscale_view(scalex=False)
                axes[0].set_xlim(-args.window, 0)
                fig.canvas.draw_idle()
            plt.pause(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
