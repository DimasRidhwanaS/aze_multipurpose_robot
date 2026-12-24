#!/usr/bin/env python3
"""Drop pyramids onto the robot in MuJoCo, to watch it keep its balance.

Needs the pyramids in the model:
    ros2 launch aze_interface main.launch.py use_sim:=true simulator:=mujoco drop_objects:=4
Then:
    ros2 run aze_core_simulator drop_objects.py                       # one every 4 s, until Ctrl-C
    ros2 run aze_core_simulator drop_objects.py --every 2 --height 1.0 --times 5
    ros2 run aze_core_simulator drop_objects.py --speed 4 --offset 0.08   # harder hits, further off centre
    ros2 run aze_core_simulator drop_objects.py --side 3                  # thrown at its front/back: tips it more

Each drop lifts the next pyramid (drop_0, drop_1, ...) to --height above the floor, right above
the robot but up to --offset off centre (random), and lets it fall: it glances off the top of
the robot and gives it a small push. Higher = harder hit. The pyramids weigh 0.15 kg.
"""
import argparse
import math
import random
import time

import rclpy
from mujoco_ros2_control_msgs.msg import FreeJointState
from mujoco_ros2_control_msgs.srv import SetFreeJointState

ROBOT_BODY = 'base_footprint'
SERVICE = '/mujoco_ros2_control_node/set_free_joint_state'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--count', type=int, default=4, help='pyramids in the model (drop_objects:= at launch)')
    ap.add_argument('--every', type=float, default=4.0, help='s between drops')
    ap.add_argument('--height', type=float, default=0.8, help='m above the floor where it is let go')
    ap.add_argument('--speed', type=float, default=0.0, help='m/s, thrown downwards at this speed (0 = just let go)')
    ap.add_argument('--side', type=float, default=0.0,
                    help='m/s: throw it at the robot\'s front or back (random) instead of dropping it on top')
    ap.add_argument('--offset', type=float, default=0.05, help='m, max distance from the robot centre')
    ap.add_argument('--times', type=int, default=0, help='number of drops, 0 = until Ctrl-C')
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = rclpy.create_node('drop_objects')
    client = node.create_client(SetFreeJointState, SERVICE)
    if not client.wait_for_service(timeout_sec=10.0):
        node.get_logger().error(f'{SERVICE} not available: is MuJoCo running?')
        return
    n = 0
    try:
        while args.times == 0 or n < args.times:
            i = n % args.count
            # spot above the robot, in the robot's own frame (x forward), a little off centre
            ang, r = random.uniform(0, 2 * math.pi), random.uniform(0.0, args.offset)
            dx, dy, z, vx = r * math.cos(ang), r * math.sin(ang), args.height, 0.0
            if args.side:
                # thrown at the body from 35 cm in front or behind, a bit above body height
                d = random.choice((-1.0, 1.0))
                dx, z, vx = -0.35 * d, 0.40, args.side * d
            yaw = random.uniform(-math.pi, math.pi)
            st = FreeJointState()
            st.name = f'drop_{i}'
            st.pose.header.frame_id = ROBOT_BODY
            st.pose.pose.position.x, st.pose.pose.position.y, st.pose.pose.position.z = dx, dy, z
            st.pose.pose.orientation.z, st.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            st.twist.header.frame_id = ROBOT_BODY   # robot frame: x forward, z up
            st.twist.twist.linear.x, st.twist.twist.linear.z = vx, -abs(args.speed)
            fut = client.call_async(SetFreeJointState.Request(free_joints=[st]))
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            res = fut.result()
            if res is None or not res.success:
                node.get_logger().error(f'drop_{i}: {res.message if res else "no answer"} '
                                        f'(started with drop_objects:={args.count} or more?)')
                return
            n += 1
            if args.side:
                node.get_logger().info(f"Throw {n}: drop_{i} at the robot's {'back' if vx > 0 else 'front'}, {args.side:.1f} m/s")
            else:
                where = ('in front' if dx > 0.01 else 'behind' if dx < -0.01 else 'on top')
                impact = math.sqrt(args.speed ** 2 + 19.62 * max(args.height - 0.35, 0))
                node.get_logger().info(f'Drop {n}: drop_{i} from {args.height:.1f} m at {impact:.1f} m/s impact, '
                                       f'{r * 100:.0f} cm off centre ({where})')
            time.sleep(args.every)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
