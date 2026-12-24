#!/usr/bin/env python3
"""Patrol a route with Nav2, or record a new route from RViz clicks.

Patrol (drive the points in order, then loop):
    ros2 launch aze_core_navigation_2d patrol.launch.py route:=office_loop
Record (click "Publish Point" in RViz at each stop; the file is written after every click):
    ros2 launch aze_core_navigation_2d patrol.launch.py record:=~/aze_routes/my_route.yaml

Route file (routes/<name>.yaml, or any path):
    frame: map
    loops: 0            # 0 = forever
    wait: 2.0           # s to stand at each point
    on_failure: skip    # skip | stop
    points:
      - {name: room_nw, x: -6.0, y: 3.0, yaw: 0.0}   # yaw optional: default faces the next point

Shows the route in RViz (/patrol/route) and its progress on /patrol/state.
Stop with Ctrl-C (cancels the current goal). Hand control and the e-stop still win.
"""
import math
import os
import signal

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def find_route(route):
    path = os.path.expanduser(route)
    if not path.endswith('.yaml'):
        path = os.path.join(get_package_share_directory('aze_core_navigation_2d'), 'routes', f'{route}.yaml')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'route not found: {path}')
    return path


class Patrol(Node):
    def __init__(self):
        super().__init__('patrol')
        self.route = self.declare_parameter('route', '').value
        self.record = os.path.expanduser(self.declare_parameter('record', '').value)
        self.loops_override = self.declare_parameter('loops', -1).value
        self.state_pub = self.create_publisher(String, '/patrol/state', LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, '/patrol/route', LATCHED)
        self.points, self.frame = [], 'map'

    def say(self, text, warn=False):
        # one call site per severity: rclpy refuses one line logging at two severities
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self.state_pub.publish(String(data=text))

    def show(self):
        arr = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL; arr.markers.append(clear)
        line = Marker(); line.header.frame_id = self.frame; line.ns = 'route'; line.id = 0
        line.type = Marker.LINE_STRIP; line.scale.x = 0.03
        line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.6, 0.0, 0.9
        for i, p in enumerate(self.points):
            pt = PointStamped().point; pt.x, pt.y, pt.z = p['x'], p['y'], 0.05
            line.points.append(pt)
            for kind, mid in (('arrow', 1000 + i), ('text', 2000 + i)):
                m = Marker(); m.header.frame_id = self.frame; m.ns = kind; m.id = mid
                m.pose.position.x, m.pose.position.y = p['x'], p['y']
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.6, 0.0, 1.0
                if kind == 'arrow':
                    m.type = Marker.ARROW; m.scale.x, m.scale.y, m.scale.z = 0.4, 0.06, 0.06
                    m.pose.orientation.z, m.pose.orientation.w = math.sin(p['yaw'] / 2), math.cos(p['yaw'] / 2)
                else:
                    m.type = Marker.TEXT_VIEW_FACING; m.scale.z = 0.25; m.pose.position.z = 0.4
                    m.text = f"{i + 1} {p['name']}"
                arr.markers.append(m)
        if len(self.points) > 1:
            line.points.append(line.points[0])   # it loops back to the start
            arr.markers.append(line)
        self.marker_pub.publish(arr)

    # ---- record -------------------------------------------------------------
    def run_record(self):
        if os.path.isfile(self.record):
            data = yaml.safe_load(open(self.record)) or {}
            self.points, self.frame = data.get('points', []), data.get('frame', 'map')
        self.show()
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)
        self.say(f'Recording to {self.record} ({len(self.points)} points so far). '
                 'In RViz, use "Publish Point" and click each stop. Ctrl-C when done.')
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)

    def on_click(self, msg):
        self.frame = msg.header.frame_id or 'map'
        self.points.append({'name': f'p{len(self.points) + 1}', 'x': round(msg.point.x, 2),
                            'y': round(msg.point.y, 2), 'yaw': 0.0})
        # face each point towards the next one (the last towards the first)
        for i, p in enumerate(self.points):
            q = self.points[(i + 1) % len(self.points)]
            if q is not p:
                p['yaw'] = round(math.atan2(q['y'] - p['y'], q['x'] - p['x']), 2)
        os.makedirs(os.path.dirname(self.record) or '.', exist_ok=True)
        with open(self.record, 'w') as f:
            f.write('# Recorded with patrol.py. Rename the points and tweak as you like.\n')
            yaml.safe_dump({'frame': self.frame, 'loops': 0, 'wait': 2.0, 'on_failure': 'skip'}, f, sort_keys=False)
            f.write('points:\n')
            for p in self.points:
                f.write(f"  - {{name: {p['name']}, x: {p['x']}, y: {p['y']}, yaw: {p['yaw']}}}\n")
        self.show()
        self.say(f"Point {len(self.points)} at ({msg.point.x:.2f}, {msg.point.y:.2f}) saved")

    # ---- patrol -------------------------------------------------------------
    def run_patrol(self):
        path = find_route(self.route)
        data = yaml.safe_load(open(path))
        self.points, self.frame = data['points'], data.get('frame', 'map')
        for i, p in enumerate(self.points):
            if 'yaw' not in p:
                q = self.points[(i + 1) % len(self.points)]
                p['yaw'] = math.atan2(q['y'] - p['y'], q['x'] - p['x']) if q is not p else 0.0
        loops = self.loops_override if self.loops_override >= 0 else int(data.get('loops', 0))
        wait, on_failure = float(data.get('wait', 2.0)), data.get('on_failure', 'skip')
        self.show()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.say(f'Route {path}: {len(self.points)} points, '
                 f"{'forever' if loops == 0 else f'{loops} loop(s)'}. Waiting for Nav2...")
        while rclpy.ok() and not self.nav.wait_for_server(timeout_sec=0.2):
            pass
        loop, done, failed = 0, 0, 0
        while rclpy.ok() and (loops == 0 or loop < loops):
            loop += 1
            for i, p in enumerate(self.points, 1):
                where = f"{p['name']} ({i}/{len(self.points)}, loop {loop})"
                self.say(f'Going to {where}')
                if self.go(p):
                    done += 1
                    self.say(f'At {where}, waiting {wait:.0f} s')
                    self.sleep(wait)
                else:
                    failed += 1
                    if on_failure == 'stop':
                        self.say(f'Could not reach {where}. Stopping (on_failure: stop)', warn=True)
                        return
                    self.say(f'Could not reach {where}. Skipping it', warn=True)
        self.say(f'Patrol finished: {done} points reached, {failed} skipped')

    def go(self, p):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.frame
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(p['x']), float(p['y'])
        yaw = float(p.get('yaw', 0.0))
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for _ in range(30):   # Nav2 refuses goals until it is fully up
            fut = self.nav.send_goal_async(goal)
            self.wait(fut)
            self.goal_handle = fut.result()
            if self.goal_handle.accepted:
                break
            self.sleep(2.0)
        else:
            return False
        res = self.goal_handle.get_result_async()
        self.wait(res)
        self.goal_handle = None
        return res.result().status == 4   # SUCCEEDED

    def wait(self, future):
        # short spins, so Ctrl-C is noticed even while nothing arrives
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.2)

    def sleep(self, seconds):
        end = self.get_clock().now().nanoseconds + seconds * 1e9   # sim time in the simulator
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def cancel(self):
        # stop the robot: a goal left running would keep driving it to the current point
        if getattr(self, 'goal_handle', None) is not None:
            fut = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            self.say('Patrol stopped, goal cancelled')


def main():
    # handle Ctrl-C ourselves, so ROS is still up to cancel the goal
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Patrol()
    try:
        if node.record:
            node.run_record()
        elif node.route:
            node.run_patrol()
        else:
            node.get_logger().error('Give route:=<name or file> to patrol, or record:=<file> to record one')
    except KeyboardInterrupt:
        signal.signal(signal.SIGINT, signal.SIG_IGN)   # a second Ctrl-C must not interrupt the cancel
        node.cancel()
    except FileNotFoundError as e:
        node.get_logger().error(str(e))
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
