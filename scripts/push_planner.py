#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
import math
import time

ROBOT_MODEL = "cube_robot"
TARGET = (7, 7)

LINEAR_SPEED = 0.3
ANGULAR_SPEED = 0.8


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_diff(a, b):
    d = a - b
    while d > math.pi: d -= 2 * math.pi
    while d < -math.pi: d += 2 * math.pi
    return d


class MoveNode(Node):

    def __init__(self):
        super().__init__('move_node')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(
            ModelStates,
            '/model_states',
            self.cb,
            10
        )

        self.x = None
        self.y = None
        self.yaw = None

        self.started = False

        self.get_logger().info("Waiting for robot...")


    def cb(self, msg):
        for i, name in enumerate(msg.name):
            if name == ROBOT_MODEL:
                p = msg.pose[i].position
                q = msg.pose[i].orientation

                self.x = p.x
                self.y = p.y
                self.yaw = yaw_from_quaternion(q)

        if not self.started and self.x is not None:
            self.started = True
            self.run()


    # ───────── MAIN LOGIC ─────────

    def run(self):
        tx, ty = TARGET

        while True:
            rclpy.spin_once(self, timeout_sec=0.05)

            cx = round(self.x)
            cy = round(self.y)

            if cx == tx and cy == ty:
                break

            if cx < tx:
                nx, ny = cx + 1, cy
            elif cx > tx:
                nx, ny = cx - 1, cy
            elif cy < ty:
                nx, ny = cx, cy + 1
            else:
                nx, ny = cx, cy - 1

            self.move_to(nx, ny)

        self.stop()
        self.get_logger().info("Reached target 🎯")


    # ───────── MOVE TO CELL ─────────

    def move_to(self, gx, gy):

        while True:
            rclpy.spin_once(self, timeout_sec=0.05)

            dx = gx - self.x
            dy = gy - self.y

            target_angle = math.atan2(dy, dx)
            err = angle_diff(target_angle, self.yaw)

            dist = math.hypot(dx, dy)

            if dist < 0.1:
                break

            msg = Twist()

            # rotate first if needed
            if abs(err) > 0.2:
                msg.angular.z = max(min(1.5 * err, 1.0), -1.0)
            else:
                msg.linear.x = LINEAR_SPEED

            self.cmd_pub.publish(msg)

            time.sleep(0.05)

        self.stop()


    def stop(self):
        self.cmd_pub.publish(Twist())
        time.sleep(0.1)


def main():
    rclpy.init()
    node = MoveNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()