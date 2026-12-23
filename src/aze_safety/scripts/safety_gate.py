#!/usr/bin/env python3
"""Last stop before the wheels: e-stop and command timeout.

    cmd_vel_in (from the collision monitor) -> [gate] -> cmd_vel_out (/cmd_vel, to the wheels)
    All geometry_msgs/TwistStamped.

  e-stop   /e_stop (std_msgs/Bool, latched): true stops the robot and blocks all commands
           until false is sent. Also stops it on the spot with one zero command.
  timeout  no command for `timeout` s -> one zero command. Gazebo's drive plugin (and many
           motor drivers) keep the last command forever, so a crashed or stalled sender would
           otherwise leave the robot driving.
State on /safety/state (std_msgs/String, latched): ok | e_stop | timeout.
"""
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SafetyGate(Node):
    def __init__(self):
        super().__init__('safety_gate')
        self.timeout = self.declare_parameter('timeout', 0.5).value
        self.frame = self.declare_parameter('frame_id', 'base_footprint').value
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel_out', 10)
        self.state_pub = self.create_publisher(String, '/safety/state', LATCHED)
        self.create_subscription(TwistStamped, 'cmd_vel_in', self.on_cmd, 10)
        self.create_subscription(Bool, '/e_stop', self.on_e_stop, LATCHED)
        self.e_stop = False
        self.last_cmd = None          # time of the last command passed on
        self.state = None
        self.create_timer(0.05, self.check_timeout)
        self.set_state('ok')

    def set_state(self, state):
        if state != self.state:
            self.state = state
            self.state_pub.publish(String(data=state))
            # one call site per level: rclpy refuses a severity change on the same line
            if state == 'ok':
                self.get_logger().info('state: ok')
            else:
                self.get_logger().warn(f'state: {state}')

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        self.pub.publish(msg)

    def on_e_stop(self, msg):
        self.e_stop = msg.data
        if self.e_stop:
            self.stop()
            self.set_state('e_stop')
        else:
            self.set_state('ok')

    def on_cmd(self, msg):
        if self.e_stop:
            return
        self.last_cmd = self.get_clock().now()
        self.pub.publish(msg)
        self.set_state('ok')

    def check_timeout(self):
        if self.e_stop or self.last_cmd is None:
            return
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        if age > self.timeout:
            self.stop()
            self.last_cmd = None      # one zero command, then quiet until the next command
            self.set_state('timeout')


def main():
    rclpy.init()
    rclpy.spin(SafetyGate())


if __name__ == '__main__':
    main()
