#!/usr/bin/env python3
"""Put the robot back upright in MuJoCo, on its legs as they are now, on the floor.

The balance controller holds the legs crouched (powered on) or folded (start_powered: false,
PARK) while it is not balancing. This script puts the robot's body upright at the start spot
(world origin, facing +x), motionless, on those legs, its lowest point (wheels, or the rest feet
under the body) on the floor:
  - powered on: it starts balancing and, after legs.rise_delay, rises to standing height
  - starting off: it rests level on wheels and rest feet, limp, until /balance_controller/power

Runs by itself at the start of every MuJoCo run (balance:=true). Run it again any time
the robot has fallen over (the tuner's Restart button does: legs fold first, then this):
    ros2 run aze_simulator start_low.py

It moves only the body (set_free_joint_state), never reset_world: a world reset rewinds the
simulator clock, and the robot's joint states and TF stall after a big jump back in time.
"""
import math
import time

import rclpy
from mujoco_ros2_control_msgs.msg import FreeJointState
from mujoco_ros2_control_msgs.srv import SetFreeJointState
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

ROBOT_BODY = 'base_footprint'
# frames whose lowest point can touch the floor, and how far below the frame that point is (m)
CONTACTS = {'left_wheel': 0.05, 'right_wheel': 0.05,          # wheel radius
            'base_link': 0.090}                                # rest feet bottom (foot_bottom in the URDF)
CLEARANCE = 0.003       # m, start this far above the floor
SETTLE = 1.5            # s for the legs to reach the crouch before reading them
SERVICE = '/mujoco_ros2_control_node/set_free_joint_state'
TIMEOUT = 15.0          # s to wait for joint states and TF


class StartLow(Node):
    def __init__(self):
        super().__init__('start_low', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.joints = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.place = self.create_client(SetFreeJointState, SERVICE)

    def on_joints(self, msg):
        self.joints = msg

    def wait(self, seconds):
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        if not self.place.wait_for_service(timeout_sec=30.0):
            self.get_logger().error(f'{SERVICE} not available: is MuJoCo running?')
            return False
        self.wait(SETTLE)   # legs folding into the crouch
        end = time.time() + TIMEOUT
        while rclpy.ok() and (self.joints is None or not all(
                self.tf.can_transform(ROBOT_BODY, w, rclpy.time.Time()) for w in ('left_wheel', 'right_wheel'))):
            if time.time() > end:
                self.get_logger().error('no joint states / TF for the wheels: is the robot running?')
                return False
            self.wait(0.1)
        # lowest point (wheels or rest feet) below base_footprint, with the legs as they are now
        low = min(self.tf.lookup_transform(ROBOT_BODY, f, rclpy.time.Time()).transform.translation.z - r
                  for f, r in CONTACTS.items() if self.tf.can_transform(ROBOT_BODY, f, rclpy.time.Time()))
        z = -low + CLEARANCE

        body = FreeJointState()          # empty frame_ids: world frame; twist left at zero
        body.name = ROBOT_BODY
        body.pose.pose.position.z = z
        fut = self.place.call_async(SetFreeJointState.Request(free_joints=[body]))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None or not res.success:
            self.get_logger().error(f'placing the robot failed: {res.message if res else "no answer"}')
            return False
        hips = [p for n, p in zip(self.joints.name, self.joints.position) if 'hip' in n]
        self.get_logger().info(f'Robot upright, legs as they are (hips {", ".join(f"{math.degrees(h):.0f}" for h in hips)} deg), '
                               f'{-z * 100:.1f} cm lower than standing.')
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
