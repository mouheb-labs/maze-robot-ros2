#!/usr/bin/env python3
"""Watch one run: true position, distance, time and wall contacts.

Start the simulation, then: python3 evaluate.py [--csv path.csv] [--timeout 300]
"""
import argparse
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import String


class Evaluator(Node):
    def __init__(self, args):
        super().__init__('evaluator', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args = args
        self.start = None      # simulation time of the first movement
        self.time = 0.0
        self.last = None
        self.distance = 0.0
        self.contacts = 0      # separate touches, not physics steps
        self.last_touch = -10.0
        self.state = ''
        self.lifted = False
        self.result = None
        self.csv = open(args.csv, 'w') if args.csv else None
        if self.csv:
            self.csv.write('time,x,y,z,yaw,roll,pitch,state,contacts\n')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/ground_truth', self.on_pose, 50)
        self.create_subscription(Contacts, '/contacts', self.on_contacts, 50)
        self.create_subscription(String, '/maze/state', self.on_state, latched)

    def on_state(self, msg):
        self.state = msg.data
        if msg.data == 'FINISHED':
            self.result = 'finished'

    def on_contacts(self, msg):
        for c in msg.contacts:
            if 'wall_' in c.collision1.name + c.collision2.name:
                if self.time - self.last_touch > 0.5:
                    self.contacts += 1
                self.last_touch = self.time
                return

    def on_pose(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        if self.start is None:
            if not self.state:
                return
            self.start = t
        self.time = t - self.start
        if self.last:
            self.distance += math.dist(self.last, (p.x, p.y))
        self.last = (p.x, p.y)
        if abs(roll) > 0.3 or abs(pitch) > 0.3 or abs(p.z) > 0.03:
            self.lifted = True
        if self.csv:
            self.csv.write(f'{self.time:.2f},{p.x:.3f},{p.y:.3f},{p.z:.4f},{yaw:.3f},{roll:.3f},{pitch:.3f},{self.state},{self.contacts}\n')
        if self.time > self.args.timeout:
            self.result = 'timeout'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv')
    parser.add_argument('--timeout', type=float, default=300)
    parser.add_argument('--size', type=float, default=2.0, help='side of the maze in metres')
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = Evaluator(args)
    while rclpy.ok() and node.result is None:
        rclpy.spin_once(node, timeout_sec=0.5)
    x, y = node.last or (0, 0)
    outside = not (0 < x < args.size and 0 < y < args.size)
    solved = node.result == 'finished' and outside and not node.lifted
    print(f'RESULT solved={solved} time={node.time:.1f}s distance={node.distance:.2f}m '
          f'wall_contacts={node.contacts} end=({x:.2f},{y:.2f}) tipped_or_lifted={node.lifted}', flush=True)


if __name__ == '__main__':
    main()
