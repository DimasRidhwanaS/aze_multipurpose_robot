#!/usr/bin/env python3
"""Move the legs continuously through ros2_control, to see that they work.

Cycles two motions on all four hips (smooth sine waves), 8 s each:
  up/down       front and rear hips turn opposite ways -> wheel moves vertically
                (front -, rear + bends the leg: wheel up; front +, rear - straightens it)
  back/forth    both hips turn the same way -> wheel swings forward and back

Best on the test stand (body fixed in the air):
    ros2 launch aze_interface main.launch.py use_sim:=true simulator:=mujoco test_stand:=true
    ros2 run aze_simulator leg_demo.py
Ctrl+C returns the legs to the standing pose.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

PERIOD = 2.0        # s per wave
PHASE_TIME = 8.0    # s per motion
CROUCH = 0.30       # rad, middle of the motion (slightly bent)
UPDOWN = 0.30       # rad, up/down amplitude
SWING = 0.35        # rad, back/forth amplitude
RATE = 100.0        # Hz


class LegDemo(Node):
    def __init__(self):
        super().__init__('leg_demo')
        self.pub = self.create_publisher(Float64MultiArray, '/hip_position_controller/commands', 10)
        self.t0 = self.get_clock().now()
        self.phase = None
        self.create_timer(1.0 / RATE, self.tick)

    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        motion = 'up/down' if int(t // PHASE_TIME) % 2 == 0 else 'back/forth'
        if motion != self.phase:
            self.phase = motion
            self.get_logger().info(f'motion: {motion}')
        s = math.sin(2 * math.pi * t / PERIOD)
        # ease in over the first second so the legs don't jump
        k = min(t, 1.0)
        if motion == 'up/down':
            front = -CROUCH + UPDOWN * s
            rear = -front
        else:
            front = -CROUCH + SWING * s
            rear = CROUCH + SWING * s
        self.send(k * front, k * rear)

    def send(self, front, rear):
        # order: left_front, left_rear, right_front, right_rear (ros2_controllers.yaml)
        self.pub.publish(Float64MultiArray(data=[front, rear, front, rear]))


def main():
    rclpy.init()
    node = LegDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    try:
        node.send(0.0, 0.0)
        node.get_logger().info('back to the standing pose')
    except Exception:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
