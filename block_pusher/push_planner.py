#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelStates
import math

MAX_LINEAR  = 0.20
MAX_ANGULAR = 2.5
BLOCK_MODEL = 'block'
TARGET_X    = 7.0
TARGET_Y    = 7.0
DIST_TOL    = 0.08
ANGLE_TOL   = 0.05
PUSH_TOL    = 0.30
BEHIND      = 0.22   # tighter — robot bumper almost touching block
SIDE        = 0.8
ANG_GAIN    = 2.5
LIN_GAIN    = 1.2

IDLE       = 'IDLE'
NAVIGATING = 'NAVIGATING'
ALIGNING   = 'ALIGNING'
PUSHING    = 'PUSHING'
DONE       = 'DONE'

def yaw_from_q(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)

def wrap(a):
    while a >  math.pi: a -= 2 * math.pi
    while a < -math.pi: a += 2 * math.pi
    return a

class PushPlanner(Node):
    def __init__(self):
        super().__init__('push_planner')
        self.create_subscription(Odometry,    '/odom',         self._odom_cb,  10)
        self.create_subscription(ModelStates, '/model_states', self._model_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.rx = self.ry = self.ryaw = None
        self.bx = self.by = None
        self.state       = IDLE
        self.waypoints   = []
        self.push_axis   = None
        self.push_yaw    = 0.0
        self.push_goal_x = 0.0   # where we want the BLOCK to end up
        self.push_goal_y = 0.0

        self.create_timer(0.05, self._control_loop)
        self.create_timer(1.0,  self._print_pos)
        self.get_logger().info('PushPlanner ready, waiting for poses...')

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        self.rx   = p.x
        self.ry   = p.y
        self.ryaw = yaw_from_q(msg.pose.pose.orientation)

    def _model_cb(self, msg):
        for i, name in enumerate(msg.name):
            if name == BLOCK_MODEL:
                self.bx = msg.pose[i].position.x
                self.by = msg.pose[i].position.y

    def _print_pos(self):
        if self.rx is None or self.bx is None:
            self.get_logger().info('Waiting for poses...')
            return
        self.get_logger().info(
            f'[{self.state:12s}] '
            f'robot=({self.rx:5.2f},{self.ry:5.2f}) yaw={math.degrees(self.ryaw):6.1f}°  '
            f'block=({self.bx:5.2f},{self.by:5.2f})  '
            f'target=({TARGET_X},{TARGET_Y})'
        )

    def _control_loop(self):
        if self.rx is None or self.bx is None:
            return
        if   self.state == IDLE:       self._next_task()
        elif self.state == NAVIGATING: self._step_nav()
        elif self.state == ALIGNING:   self._step_align()
        elif self.state == PUSHING:    self._step_push()
        elif self.state == DONE:       self._stop()

    def _next_task(self):
        if round(self.bx) < TARGET_X:
            self.get_logger().info(f'Phase 1: push +X  bx={self.bx:.2f}')
            self.push_axis   = 'x'
            self.push_yaw    = 0.0
            self.push_goal_x = round(self.bx) + 1.0
            self.push_goal_y = self.by
            self._queue_approach('x')
            self.state = NAVIGATING
        elif round(self.by) < TARGET_Y:
            self.get_logger().info(f'Phase 2: push +Y  by={self.by:.2f}')
            self.push_axis   = 'y'
            self.push_yaw    = math.pi / 2.0
            self.push_goal_x = self.bx
            self.push_goal_y = round(self.by) + 1.0
            self._queue_approach('y')
            self.state = NAVIGATING
        else:
            self.get_logger().info('Block at target — DONE!')
            self.state = DONE

    def _queue_approach(self, axis):
        # Re-read CURRENT block position for fresh waypoints
        bx, by, rx, ry = self.bx, self.by, self.rx, self.ry
        if axis == 'x':
            side = 1.0 if ry <= by else -1.0
            self.waypoints = [
                (rx,          by + side * SIDE),
                (bx - BEHIND, by + side * SIDE),
                (bx - BEHIND, by),              # lock onto block's Y row
            ]
        else:
            side = 1.0 if rx <= bx else -1.0
            self.waypoints = [
                (bx + side * SIDE, ry),
                (bx + side * SIDE, by - BEHIND),
                (bx,               by - BEHIND), # lock onto block's X column
            ]
        self.get_logger().info(
            f'  waypoints: {[(round(w[0],2),round(w[1],2)) for w in self.waypoints]}')

    def _step_nav(self):
        if not self.waypoints:
            self._stop()
            self.state = ALIGNING
            self.get_logger().info(
                f'  approach done → aligning to {math.degrees(self.push_yaw):.0f}°')
            return

        gx, gy = self.waypoints[0]
        dx, dy = gx - self.rx, gy - self.ry
        dist   = math.hypot(dx, dy)

        if dist < DIST_TOL:
            self.get_logger().info(f'  wp ({gx:.2f},{gy:.2f}) reached')
            self.waypoints.pop(0)
            self._stop()
            return

        desired = math.atan2(dy, dx)
        err     = wrap(desired - self.ryaw)
        msg     = Twist()
        if abs(err) > ANGLE_TOL:
            msg.angular.z = max(min(ANG_GAIN * err, MAX_ANGULAR), -MAX_ANGULAR)
        else:
            msg.linear.x  = min(MAX_LINEAR, LIN_GAIN * dist)
            msg.angular.z = max(min(ANG_GAIN * err, MAX_ANGULAR), -MAX_ANGULAR)
        self.cmd_pub.publish(msg)

    def _step_align(self):
        err = wrap(self.push_yaw - self.ryaw)
        if abs(err) < 0.03:
            self._stop()
            self.state = PUSHING
            self.get_logger().info(
                f'  aligned! pushing block to '
                f'({self.push_goal_x:.1f},{self.push_goal_y:.1f})')
            return
        msg = Twist()
        msg.angular.z = max(min(ANG_GAIN * err, MAX_ANGULAR), -MAX_ANGULAR)
        self.cmd_pub.publish(msg)

    def _step_push(self):
        # Check if block reached its 1-cell goal
        if self.push_axis == 'x':
            done = (self.bx >= self.push_goal_x - PUSH_TOL)
        else:
            done = (self.by >= self.push_goal_y - PUSH_TOL)

        if done:
            self.get_logger().info('  push complete')
            self._stop()
            self.state = IDLE
            return

        # ── Key fix: track block live, not a fixed target ──────────────────
        # Robot should stay directly behind block in the push axis
        if self.push_axis == 'x':
            # Stay at same Y as block, push in X
            dy  = self.by - self.ry          # lateral error
            err = wrap(self.push_yaw - self.ryaw)
            # Blend heading correction with lateral correction
            lateral_correction = ANG_GAIN * dy
            msg = Twist()
            msg.linear.x  = MAX_LINEAR
            msg.angular.z = max(min(err * ANG_GAIN + lateral_correction,
                                    MAX_ANGULAR), -MAX_ANGULAR)
        else:
            # Stay at same X as block, push in Y
            dx  = self.bx - self.rx
            err = wrap(self.push_yaw - self.ryaw)
            lateral_correction = ANG_GAIN * dx
            msg = Twist()
            msg.linear.x  = MAX_LINEAR
            msg.angular.z = max(min(err * ANG_GAIN + lateral_correction,
                                    MAX_ANGULAR), -MAX_ANGULAR)

        self.cmd_pub.publish(msg)

    def _stop(self):
        self.cmd_pub.publish(Twist())

def main():
    rclpy.init()
    node = PushPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
