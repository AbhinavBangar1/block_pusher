#!/usr/bin/env python3
"""
push_planner.py — sequential primitive planner (final)

Every move = two atomic steps:
  1. ROTATE in place until facing target (linear=0)
  2. DRIVE straight until waypoint reached (angular=0)

No mixed linear+angular. No grid lock. No intersection check.
After every push: REVERSE one cell back before replanning.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelStates
import math

# ── Robot limits ──────────────────────────────────────────────────────────────
MAX_LINEAR  = 0.15
MAX_ANGULAR = 1.0

# ── Velocity profiles ─────────────────────────────────────────────────────────
LIN_DECEL   = 0.10
ANG_DECEL   = 0.3

# ── Thresholds ────────────────────────────────────────────────────────────────
WAYPOINT_TOL = 0.08
HEADING_TOL  = 0.02

# ── World ─────────────────────────────────────────────────────────────────────
BLOCK_MODEL  = 'block'
TARGET_X     = 7
TARGET_Y     = 7

# ── Headings ──────────────────────────────────────────────────────────────────
EAST  =  0.0
NORTH =  math.pi / 2.0
WEST  =  math.pi
SOUTH = -math.pi / 2.0

# ── States ────────────────────────────────────────────────────────────────────
IDLE      = 'IDLE'
ROTATING  = 'ROTATING'
DRIVING   = 'DRIVING'
PUSHING   = 'PUSHING'
REVERSING = 'REVERSING'
DONE      = 'DONE'


def yaw_from_q(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap(a):
    while a >  math.pi: a -= 2 * math.pi
    while a < -math.pi: a += 2 * math.pi
    return a


def snap(v):
    return int(round(v))


class PushPlanner(Node):

    def __init__(self):
        super().__init__('push_planner')
        self.create_subscription(Odometry,    '/odom',
                                 self._odom_cb,  10)
        self.create_subscription(ModelStates, '/model_states',
                                 self._model_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.rx = self.ry = self.ryaw = None
        self.bx = self.by = None

        self.state             = IDLE
        self.waypoints         = []
        self.target_x          = None
        self.target_y          = None
        self.target_yaw        = None
        self.then_push         = False
        self._push_pending     = False
        self.push_goal_x       = None
        self.push_goal_y       = None
        self._reverse_target_x = None
        self._reverse_target_y = None
        self._aligned_ticks    = 0

        self.create_timer(0.05, self._loop)
        self.create_timer(1.0,  self._print)
        self.get_logger().info('PushPlanner ready...')

    # ── Callbacks ─────────────────────────────────────────────────────────────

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

    def _print(self):
        if self.rx is None or self.bx is None:
            self.get_logger().info('Waiting for poses...')
            return
        self.get_logger().info(
            f'[{self.state:10s}] '
            f'robot=({self.rx:5.2f},{self.ry:5.2f}) '
            f'yaw={math.degrees(self.ryaw):6.1f}°  '
            f'block=({self.bx:5.2f},{self.by:5.2f})'
        )

    # ── Main loop ─────────────────────────────────────────────────────────────

    def _loop(self):
        if self.rx is None or self.bx is None:
            return
        if   self.state == IDLE:      self._do_idle()
        elif self.state == ROTATING:  self._do_rotate()
        elif self.state == DRIVING:   self._do_drive()
        elif self.state == PUSHING:   self._do_push()
        elif self.state == REVERSING: self._do_reverse()
        elif self.state == DONE:      self._stop()

    # ── IDLE ──────────────────────────────────────────────────────────────────

    def _do_idle(self):
        # Float comparison throughout — never snap() for decisions
        if self.bx < TARGET_X - 0.10:
            bxi = snap(self.bx)
            byi = snap(self.by)
            self.push_goal_x = TARGET_X
            self.push_goal_y = byi
            self.get_logger().info(
                f'Push +X  block=({self.bx:.2f},{self.by:.2f})  '
                f'approach=({bxi-1},{byi})')
            self._go_to(bxi - 1, byi, then_push=True)

        elif self.by < TARGET_Y - 0.10:
            bxi = snap(self.bx)
            byi = snap(self.by)
            self.push_goal_x = bxi
            self.push_goal_y = TARGET_Y
            self.get_logger().info(
                f'Push +Y  block=({self.bx:.2f},{self.by:.2f})  '
                f'approach=({bxi},{byi-1})')
            self._go_to(bxi, byi - 1, then_push=True)

        else:
            self.get_logger().info('DONE — block at target!')
            self.state = DONE

    # ── Path planner ──────────────────────────────────────────────────────────

    def _go_to(self, gx, gy, then_push=False):
        self.then_push = then_push
        self.waypoints = []
        rx_i = snap(self.rx)
        ry_i = snap(self.ry)

        x = rx_i
        while x != gx:
            x += 1 if gx > x else -1
            self.waypoints.append((float(x), float(ry_i)))

        y = ry_i
        while y != gy:
            y += 1 if gy > y else -1
            self.waypoints.append((float(gx), float(y)))

        self.get_logger().info(f'  waypoints: {self.waypoints}')
        self._next_waypoint()

    # ── Waypoint executor ─────────────────────────────────────────────────────

    def _next_waypoint(self):
        if not self.waypoints:
            if self.then_push:
                self._start_push()
            else:
                self.state = IDLE
            return

        nx, ny = self.waypoints.pop(0)
        self.target_x = nx
        self.target_y = ny

        # Snapped position → always exact cardinal heading
        dx = nx - float(snap(self.rx))
        dy = ny - float(snap(self.ry))
        self.target_yaw = math.atan2(dy, dx)

        self.get_logger().info(
            f'  → ({nx:.0f},{ny:.0f})  '
            f'heading={math.degrees(self.target_yaw):.1f}°')
        self.state = ROTATING

    # ── ROTATING ──────────────────────────────────────────────────────────────

    def _do_rotate(self):
        err = wrap(self.target_yaw - self.ryaw)

        if abs(err) < HEADING_TOL:
            self._stop()
            self._aligned_ticks += 1
            if self._aligned_ticks >= 8:   # 0.4s full stop before moving
                self._aligned_ticks = 0
                if self._push_pending:
                    self._push_pending = False
                    self.state = PUSHING
                else:
                    self.state = DRIVING
            return

        self._aligned_ticks = 0
        speed = min(MAX_ANGULAR, math.sqrt(2.0 * ANG_DECEL * abs(err)))
        msg   = Twist()
        msg.linear.x  = 0.0
        msg.angular.z = math.copysign(speed, err)
        self.cmd_pub.publish(msg)

    # ── DRIVING ───────────────────────────────────────────────────────────────

    def _do_drive(self):
        dx   = self.target_x - self.rx
        dy   = self.target_y - self.ry
        dist = math.hypot(dx, dy)

        if dist < WAYPOINT_TOL:
            self.get_logger().info(
                f'  reached ({self.target_x:.0f},{self.target_y:.0f})')
            self._stop()
            self._next_waypoint()
            return

        speed = min(MAX_LINEAR, math.sqrt(2.0 * LIN_DECEL * dist))
        msg   = Twist()
        msg.linear.x  = speed
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    # ── PUSHING ───────────────────────────────────────────────────────────────

    def _start_push(self):
        dx = self.push_goal_x - snap(self.bx)
        dy = self.push_goal_y - snap(self.by)

        if   dx > 0: self.target_yaw = EAST
        elif dx < 0: self.target_yaw = WEST
        elif dy > 0: self.target_yaw = NORTH
        else:        self.target_yaw = SOUTH

        self.get_logger().info(
            f'  push → ({self.push_goal_x},{self.push_goal_y})  '
            f'heading={math.degrees(self.target_yaw):.1f}°')
        self.then_push     = False
        self._push_pending = True
        self.state         = ROTATING

    def _do_push(self):
        # Float done check — never snap()
        if self.target_yaw == EAST:
            done = self.bx >= float(self.push_goal_x) - 0.10
        elif self.target_yaw == WEST:
            done = self.bx <= float(self.push_goal_x) + 0.10
        elif self.target_yaw == NORTH:
            done = self.by >= float(self.push_goal_y) - 0.10
        else:  # SOUTH
            done = self.by <= float(self.push_goal_y) + 0.10

        if done:
            self.get_logger().info(
                f'  push done  block=({self.bx:.2f},{self.by:.2f})')
            self._stop()

            # Reverse one cell back so next approach doesn't go through block
            if self.target_yaw == EAST:
                self._reverse_target_x = float(snap(self.rx) - 1)
                self._reverse_target_y = float(snap(self.ry))
            elif self.target_yaw == WEST:
                self._reverse_target_x = float(snap(self.rx) + 1)
                self._reverse_target_y = float(snap(self.ry))
            elif self.target_yaw == NORTH:
                self._reverse_target_x = float(snap(self.rx))
                self._reverse_target_y = float(snap(self.ry) - 1)
            else:  # SOUTH
                self._reverse_target_x = float(snap(self.rx))
                self._reverse_target_y = float(snap(self.ry) + 1)

            self.get_logger().info(
                f'  reversing to ({self._reverse_target_x:.0f},'
                f'{self._reverse_target_y:.0f})')
            self.state = REVERSING
            return

        msg = Twist()
        msg.linear.x  = MAX_LINEAR
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    # ── REVERSING ─────────────────────────────────────────────────────────────

    def _do_reverse(self):
        dx   = self._reverse_target_x - self.rx
        dy   = self._reverse_target_y - self.ry
        dist = math.hypot(dx, dy)

        if dist < WAYPOINT_TOL:
            self.get_logger().info('  reverse done')
            self._stop()
            self.state = IDLE
            return

        # Pure reverse — negative linear, zero angular
        speed = min(MAX_LINEAR, math.sqrt(2.0 * LIN_DECEL * dist))
        msg   = Twist()
        msg.linear.x  = -speed
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    # ── Stop ──────────────────────────────────────────────────────────────────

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