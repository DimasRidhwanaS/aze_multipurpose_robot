#!/usr/bin/env python3
"""Put the robot back upright in MuJoCo, on its legs as they are now (crouched), wheels on the floor.

The balance controller crouches the legs whenever it is not balancing. This script then
resets the world with the robot standing upright on those crouched legs; the controller
starts balancing and, after legs.rise_delay, rises to standing height.

Runs by itself at the start of every MuJoCo run (balance:=true). Run it again any time
the robot has fallen over:
    ros2 run aze_simulator start_low.py
"""
import math
import time

import rclpy
from mujoco_ros2_control_msgs.msg import FreeJointState
from mujoco_ros2_control_msgs.srv import ResetWorld
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

ROBOT_BODY = 'base_footprint'
WHEELS = ['left_wheel', 'right_wheel']
WHEEL_RADIUS = 0.05     # m
CLEARANCE = 0.003       # m, start this far above the floor
SETTLE = 1.5            # s for the legs to reach the crouch before reading them
SERVICE = '/mujoco_ros2_control_node/reset_world'


class StartLow(Node):
    def __init__(self):
        super().__init__('start_low', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.joints = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.reset = self.create_client(ResetWorld, SERVICE)

    def on_joints(self, msg):
        self.joints = msg

    def wait(self, seconds):
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        if not self.reset.wait_for_service(timeout_sec=30.0):
            self.get_logger().error(f'{SERVICE} not available: is MuJoCo running?')
            return False
        self.wait(SETTLE)   # legs folding into the crouch
        while rclpy.ok() and (self.joints is None or not all(
                self.tf.can_transform(ROBOT_BODY, w, rclpy.time.Time()) for w in WHEELS)):
            self.wait(0.1)
        # lowest wheel centre below base_footprint, with the legs as they are now
        low = min(self.tf.lookup_transform(ROBOT_BODY, w, rclpy.time.Time()).transform.translation.z for w in WHEELS)
        z = -low + WHEEL_RADIUS + CLEARANCE

        req = ResetWorld.Request()
        js = req.state_overrides.joint_states
        js.name = list(self.joints.name)
        js.position = list(self.joints.position)
        js.velocity = [0.0] * len(js.name)
        body = FreeJointState()
        body.name = ROBOT_BODY
        body.pose.pose.position.z = z
        req.state_overrides.free_joints = [body]
        fut = self.reset.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or not res.success:
            self.get_logger().error(f'reset failed: {res.message if res else "no answer"}')
            return False
        hips = [p for n, p in zip(js.name, js.position) if 'hip' in n]
        self.get_logger().info(f'Robot upright, legs crouched (hips {", ".join(f"{math.degrees(h):.0f}" for h in hips)} deg), '
                               f'{-z * 100:.1f} cm lower than standing. Balancing, then rising.')
        return True


def main():
    rclpy.init()
    node = StartLow()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
