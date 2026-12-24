#!/usr/bin/env python3
"""Standard balance test: the same moves every time, then a score card. For tuning the gains.

Needs MuJoCo with the balance controller running. For the hit, also one droppable box:
    ros2 launch aze_interface main.launch.py use_sim:=true simulator:=mujoco drop_objects:=1 drop_shape:=box
Then:
    ros2 run aze_balance_controller balance_test.py
    ros2 run aze_balance_controller balance_test.py --log ~/tuning.csv    # also add a line to a CSV
    ros2 run aze_balance_controller balance_test.py --skip hit --speed 0.4

Change gains in between with ros2 param set /balance_controller <name> <value> (no relaunch).

Sequence (switches the robot on first if it is off, waits until it stands):
  still   3 s standing still
  fwd     speed step to +speed, then stop
  back    speed step to -speed, then stop
  turn    yaw step to +yaw, then stop
  hit     a box thrown at its front (--hit-speed m/s), skipped without drop_objects
"""
import argparse
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.srv import GetParameters, ListParameters
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool

CTRL = '/balance_controller'
# ~/debug: [pitch, pitch_target, speed, speed_cmd, yaw_rate, yaw_cmd, left_torque, right_torque, bend]
PITCH, TARGET, SPEED, SPEED_CMD, YAW, YAW_CMD, TL, TR, BEND = range(9)


class Tester:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node('balance_test')
        self.samples = []          # (t, debug list)
        self.state = ''
        self.fell = []
        self.node.create_subscription(Float64MultiArray, f'{CTRL}/debug', self.on_debug, 50)
        qos = rclpy.qos.QoSProfile(depth=10, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, f'{CTRL}/state', self.on_state, qos)
        self.cmd_pub = self.node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.cmd = (0.0, 0.0)

    # ---------- plumbing ----------
    def on_debug(self, msg):
        self.samples.append((time.monotonic(), list(msg.data)))

    def on_state(self, msg):
        self.state = msg.data
        if msg.data.startswith('FALLEN'):
            self.fell.append(time.monotonic())

    def wait(self, seconds):
        """Spin for `seconds`, sending the current command at 20 Hz."""
        end = time.monotonic() + seconds
        next_cmd = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= next_cmd:
                m = TwistStamped()
                m.header.stamp = self.node.get_clock().now().to_msg()
                m.twist.linear.x, m.twist.angular.z = self.cmd
                self.cmd_pub.publish(m)
                next_cmd = time.monotonic() + 0.05
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def call(self, srv_type, name, request, timeout=5.0):
        client = self.node.create_client(srv_type, name)
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        return fut.result()

    def gains(self):
        names = self.call(ListParameters, f'{CTRL}/list_parameters', ListParameters.Request())
        if names is None:
            return {}
        law = self.call(GetParameters, f'{CTRL}/get_parameters', GetParameters.Request(names=['law']))
        prefix = law.values[0].string_value + '.' if law and law.values else 'pid.'
        wanted = sorted(n for n in names.result.names if n.startswith(prefix)) + ['max_wheel_torque']
        res = self.call(GetParameters, f'{CTRL}/get_parameters', GetParameters.Request(names=wanted))
        return {n: v.double_value for n, v in zip(wanted, res.values)} if res else {}

    def window(self, t0, t1):
        return [d for t, d in self.samples if t0 <= t < t1]

    # ---------- phases ----------
    def get_ready(self):
        self.wait(1.0)
        if not self.samples:
            raise RuntimeError(f'nothing on {CTRL}/debug: is MuJoCo running with balance:=true?')
        if self.state.startswith(('OFF', 'PARK')):
            print('Robot is off: switching it on')
            self.call(SetBool, f'{CTRL}/power', SetBool.Request(data=True))
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            self.wait(0.2)
            d = self.samples[-1][1]
            if self.state.startswith('BALANCING') and abs(d[BEND]) < 0.02:
                self.wait(2.0)     # settle after rising
                return
        raise RuntimeError(f'robot not balancing at full height after 30 s (state: {self.state})')

    def step(self, speed, yaw, hold, stop):
        """Command (speed, yaw) for `hold` s, then 0 for `stop` s. Returns (t_start, t_stop, t_end)."""
        t0 = time.monotonic()
        self.cmd = (speed, yaw)
        self.wait(hold)
        t1 = time.monotonic()
        self.cmd = (0.0, 0.0)
        self.wait(stop)
        return t0, t1, time.monotonic()

    def throw(self):
        try:
            from mujoco_ros2_control_msgs.msg import FreeJointState
            from mujoco_ros2_control_msgs.srv import SetFreeJointState
        except ImportError:
            return 'no mujoco_ros2_control_msgs'
        st = FreeJointState()
        st.name = 'drop_0'
        st.pose.header.frame_id = st.twist.header.frame_id = 'base_footprint'
        st.pose.pose.position.x, st.pose.pose.position.z = 0.35, 0.40     # 35 cm in front
        st.pose.pose.orientation.w = 1.0
        st.twist.twist.linear.x = -self.args.hit_speed                  # thrown backwards at it
        res = self.call(SetFreeJointState, '/mujoco_ros2_control_node/set_free_joint_state',
                        SetFreeJointState.Request(free_joints=[st]))
        if res is None:
            return 'MuJoCo service not available'
        return '' if res.success else 'no drop_0 (launch with drop_objects:=1 drop_shape:=box)'


# ---------- metrics ----------
def deg(x):
    return math.degrees(x)


def smooth(values, n=5):
    out, acc = [], []
    for v in values:
        acc.append(v)
        acc = acc[-n:]
        out.append(sum(acc) / len(acc))
    return out


def step_metrics(data, idx, target, dt=0.02):
    """Rise time to 90 %, overshoot %, steady error % (last 1 s) of a step to `target`."""
    v = smooth([d[idx] for d in data])
    if not v or target == 0:
        return math.nan, math.nan, math.nan
    rise = next((i * dt for i, x in enumerate(v) if x / target >= 0.9), math.nan)
    peak = max(x / target for x in v)
    tail = v[-int(1.0 / dt):]
    steady = sum(tail) / len(tail) / target
    return rise, max(0.0, (peak - 1.0) * 100), (steady - 1.0) * 100


def stop_metrics(data, idx, before, dt=0.02, band=0.03):
    """After the command goes to 0: undershoot (opposite way, in units) and settling time into +-band."""
    v = smooth([d[idx] for d in data])
    if not v:
        return math.nan, math.nan
    sign = 1.0 if before > 0 else -1.0
    under = max(0.0, max(-sign * x for x in v))
    settle = next((i * dt for i in range(len(v)) if all(abs(x) < band for x in v[i:])), math.nan)
    return under, settle


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--speed', type=float, default=0.3, help='m/s for the speed steps')
    ap.add_argument('--yaw', type=float, default=1.0, help='rad/s for the turn step')
    ap.add_argument('--hit-speed', type=float, default=4.0, help='m/s the box is thrown at')
    ap.add_argument('--skip', nargs='*', default=[], choices=['fwd', 'back', 'turn', 'hit'], help='phases to leave out')
    ap.add_argument('--log', default='', help='append the results as a line to this CSV file')
    ap.add_argument('--dump', default='', help='save every ~/debug sample of the run to this CSV (for plotting)')
    ap.add_argument('--note', default='', help='text saved with the results in --log')
    args = ap.parse_args()

    rclpy.init()
    t = Tester(args)
    rows = []          # (name, value, unit, what is good)
    try:
        gains = t.gains()
        t.get_ready()
        fell_before = len(t.fell)

        t0 = time.monotonic()
        t.wait(3.0)
        still = t.window(t0, time.monotonic())
        p = [d[PITCH] for d in still]
        mean = sum(p) / len(p)
        rows += [('still: tilt wobble (max)', deg(max(abs(x - mean) for x in p)), 'deg', 'small'),
                 ('still: lean', deg(mean), 'deg', 'near the balance point')]
        max_torque = gains.get('max_wheel_torque', 0.8)

        moves = []
        if 'fwd' not in args.skip:
            moves.append(('fwd', args.speed, 0.0))
        if 'back' not in args.skip:
            moves.append(('back', -args.speed, 0.0))
        for name, sp, _ in moves:
            a, b, c = t.step(sp, 0.0, 5.0, 4.0)
            run, stop = t.window(a, b), t.window(b, c)
            rise, over, steady = step_metrics(run, SPEED, sp)
            under, settle = stop_metrics(stop, SPEED, sp)
            tilt = max(abs(d[PITCH]) for d in run + stop)
            rows += [(f'{name}: rise time to 90 %', rise, 's', 'short'),
                     (f'{name}: overshoot', over, '%', '< 15'),
                     (f'{name}: error at end of step', steady, '%', 'near 0'),
                     (f'{name}: stop, rolls back', under, 'm/s', 'small'),
                     (f'{name}: stop, settled after', settle, 's', 'short'),
                     (f'{name}: max tilt', deg(tilt), 'deg', 'small')]

        if 'turn' not in args.skip:
            a, b, c = t.step(0.0, args.yaw, 4.0, 2.0)
            rise, over, steady = step_metrics(t.window(a, b), YAW, args.yaw)
            rows += [('turn: rise time to 90 %', rise, 's', 'short'),
                     ('turn: overshoot', over, '%', '< 15'),
                     ('turn: error at end of step', steady, '%', 'near 0')]

        if 'hit' not in args.skip:
            why = t.throw()
            if why:
                rows.append((f'hit: skipped ({why})', math.nan, '', ''))
            else:
                a = time.monotonic()
                t.wait(4.0)
                hit = t.window(a, time.monotonic())
                dev = [abs(d[PITCH] - d[TARGET]) for d in hit]
                peak = max(dev)
                i_peak = dev.index(peak)
                back = next((i for i in range(i_peak, len(dev)) if all(x < math.radians(0.5) for x in dev[i:])), None)
                rows += [('hit: max tilt off target', deg(peak), 'deg', 'small'),
                         ('hit: back within 0.5 deg after', (back - i_peak) * 0.02 if back else math.nan, 's', 'short')]

        everything = [d for _, d in t.samples]
        sat = sum(1 for d in everything if max(abs(d[TL]), abs(d[TR])) >= 0.98 * max_torque) / max(1, len(everything))
        rows.append(('wheel torque at the limit', sat * 100, '% of time', 'near 0'))
        fell = len(t.fell) > fell_before
        rows.append(('fell over', 'YES' if fell else 'no', '', 'no'))
    finally:
        t.cmd = (0.0, 0.0)
        if rclpy.ok():
            t.wait(0.3)

    # ---------- score card ----------
    print('\n=== Balance test ===')
    print('gains: ' + ', '.join(f'{k.split(".", 1)[-1]}={v:g}' for k, v in gains.items()))
    print(f'{"":34s} {"value":>8s}  {"unit":10s} good')
    for name, val, unit, good in rows:
        sval = val if isinstance(val, str) else ('   -' if math.isnan(val) else f'{val:8.2f}')
        print(f'{name:34s} {sval:>8s}  {unit:10s} {good}')

    if args.dump:
        path = os.path.expanduser(args.dump)
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'pitch', 'pitch_target', 'speed', 'speed_cmd', 'yaw_rate', 'yaw_cmd',
                        'left_torque', 'right_torque', 'bend'])
            t_start = t.samples[0][0] if t.samples else 0.0
            for ts, d in t.samples:
                w.writerow([round(ts - t_start, 3)] + [round(x, 5) for x in d])
        print(f'samples saved to {path}')

    if args.log:
        path = os.path.expanduser(args.log)
        new = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['time', 'note'] + list(gains) + [r[0] for r in rows])
            w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), args.note] + list(gains.values()) +
                       [r[1] if isinstance(r[1], str) else round(r[1], 3) for r in rows])
        print(f'\nadded to {path}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
