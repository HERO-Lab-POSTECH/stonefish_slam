#!/usr/bin/env python3
"""DVL bottom-lock loss as a live test condition (evaluation tooling, not part of the estimator).

Relays the replayed DVL topic and, for messages whose header stamp lies in [t_start, t_start + length],
marks the reading invalid (velocity_covariance -1, the message's own convention, and an out-of-range
velocity), which the dead-reckoning node treats as a dropout (core/dead_reckoning.py send_odometry:
keep the last valid velocity; with feat/eval-localization 8f22473 also grow the position covariance).
The window is the offline realisation's (resolve_with_camera.py --outage, seed 0), given in the
recording's own time, so the off and on runs see the same outage.

usage (inside the replay container, bag played with --remap /bluerov2/dvl:=/bluerov2/dvl_raw):
  python3 dvl_outage_relay.py <t_start_abs_s> <length_s> [in_topic] [out_topic]
"""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from stonefish_msgs.msg import DVL

INVALID_VELOCITY = 99.0      # any value above the node's dvl_max_velocity (0.3 m/s) marks the reading invalid


class Relay(Node):
    def __init__(self, t0, length, src, dst):
        super().__init__('dvl_outage_relay')
        self.t0, self.t1 = t0, t0 + length
        self.n_in = self.n_out = 0
        self.pub = self.create_publisher(DVL, dst, qos_profile_sensor_data)
        self.create_subscription(DVL, src, self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'[INSTR] dvl_outage window {self.t0:.3f} .. {self.t1:.3f} s, {src} -> {dst}')

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 <= t <= self.t1:
            # stonefish_msgs/DVL convention: covariance -1 = invalid measurement; the velocity is also
            # put out of range so a node that checks only dvl_max_velocity sees it too
            m.velocity_covariance = [-1.0] * 9
            m.velocity.x = m.velocity.y = m.velocity.z = INVALID_VELOCITY
            self.n_out += 1
            if self.n_out == 1:
                self.get_logger().info(f'[INSTR] dvl_outage start at {t:.3f}')
        elif t > self.t1 and self.n_out and not self.n_in:
            self.n_in = 1
            self.get_logger().info(f'[INSTR] dvl_outage end at {t:.3f}, {self.n_out} readings invalidated')
        self.pub.publish(m)


def main():
    rclpy.init()
    a = sys.argv[1:]
    node = Relay(float(a[0]), float(a[1]), a[2] if len(a) > 2 else '/bluerov2/dvl_raw',
                 a[3] if len(a) > 3 else '/bluerov2/dvl')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
