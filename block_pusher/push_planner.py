#!/usr/bin/env python3
"""
push_planner.py — sequential primitive planner (final)

Every move = two atomic steps:
  1. ROTATE in place until facing target (linear=0)
  2. DRIVE straight until waypoint reached (angular=0)

No mixed linear+angular. No grid lock. No intersection check.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelStates
import math

# ── Robot limits ──────────────────────────────────────────────────────────────
MAX_LINEAR  = 0.15   # m/s
MAX_ANGULAR = 1.0    # rad/s — slower rotation = less overshoot

# ── Velocity profiles ─────────────────────────────────────────────────────────
# v = min(MAX, sqrt(2 * DECEL * remaining))
# Naturally ramps down to near-zero at target
LIN_DECEL   = 0.10   # m/s²
ANG_DECEL   = 0.3  # rad/s²

# ── Thresholds ────────────────────────────────────────────────────────────────
WAYPOINT_TOL = 0.08  # m   — close enough to waypoint
HEADING_TOL  = 0.02  # rad — close enough to target heading (~2.3°)
PUSH_TOL     = 0.40  # m   — block moved enough for one cell
DRIFT_TOL    = 0.15  # m   — perpendicular block drift needing correction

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
IDLE     = 'IDLE'
ROTATING = 'ROTATING'
DRIVING  = 'DRIVING'
PUSHING  = 'PUSHING'
DONE     = 'DONE'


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

        self.state        = IDLE
        self.waypoints    = []       # list of (x, y) float targets
        self.target_x     = None
        self.target_y     = None
        self.target_yaw   = None
        self.then_push    = False
        self._push_pending = False
        self.push_goal_x  = None
        self.push_goal_y  = None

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
        if   self.state == IDLE:     self._do_idle()
        elif self.state == ROTATING: self._do_rotate()
        elif self.state == DRIVING:  self._do_drive()
        elif self.state == PUSHING:  self._do_push()
        elif self.state == DONE:     self._stop()

    # ── IDLE ──────────────────────────────────────────────────────────────────

    def _do_idle(self):
        bxi = snap(self.bx)
        byi = snap(self.by)

        if bxi < TARGET_X:
            # Check Y drift (perpendicular to push direction)
            y_drift = abs(self.by - byi)
            if y_drift >= DRIFT_TOL:
                self.get_logger().info(
                    f'Y drift={y_drift:.2f} — correcting')
                self._plan_correction(bxi, byi, axis='y')
                return

            self.push_goal_x = bxi + 1
            self.push_goal_y = byi
            self.get_logger().info(
                f'Push +X  block=({bxi},{byi})  '
                f'approach=({bxi-1},{byi})')
            self._go_to(bxi - 1, byi, then_push=True)

        elif byi < TARGET_Y:
            # Check X drift (perpendicular to push direction)
            x_drift = abs(self.bx - bxi)
            if x_drift >= DRIFT_TOL:
                self.get_logger().info(
                    f'X drift={x_drift:.2f} — correcting')
                self._plan_correction(bxi, byi, axis='x')
                return

            self.push_goal_x = bxi
            self.push_goal_y = byi + 1
            self.get_logger().info(
                f'Push +Y  block=({bxi},{byi})  '
                f'approach=({bxi},{byi-1})')
            self._go_to(bxi, byi - 1, then_push=True)

        else:
            self.get_logger().info('DONE — block at target!')
            self.state = DONE

    # ── Drift correction ──────────────────────────────────────────────────────

    def _plan_correction(self, bxi, byi, axis):
        if axis == 'y':
            if self.by > byi:
                # Drifted north → push south → approach from north
                self.push_goal_x = bxi
                self.push_goal_y = byi
                self._go_to(bxi, byi + 1, then_push=True)
            else:
                # Drifted south → push north → approach from south
                self.push_goal_x = bxi
                self.push_goal_y = byi
                self._go_to(bxi, byi - 1, then_push=True)
        else:
            if self.bx > bxi:
                self.push_goal_x = bxi
                self.push_goal_y = byi
                self._go_to(bxi + 1, byi, then_push=True)
            else:
                self.push_goal_x = bxi
                self.push_goal_y = byi
                self._go_to(bxi - 1, byi, then_push=True)

    # ── Path planner: integer grid waypoints, X-first then Y ─────────────────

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

        # Compute required heading from current position to waypoint
        dx = nx - float(snap(self.rx))
        dy = ny - float(snap(self.ry))
        self.target_yaw = math.atan2(dy, dx)

        self.get_logger().info(
            f'  → ({nx:.0f},{ny:.0f})  '
            f'heading={math.degrees(self.target_yaw):.1f}°')
        self.state = ROTATING

    # ── ROTATING: pure angular, zero linear ───────────────────────────────────

    def _do_rotate(self):
        err = wrap(self.target_yaw - self.ryaw)

        if abs(err) < HEADING_TOL:
            self._stop()
            # Wait here — do NOT transition yet
            # Next tick will have near-zero angular velocity
            # Only transition when BOTH heading error AND rate are small
            self._aligned_ticks = getattr(self, '_aligned_ticks', 0) + 1
            if self._aligned_ticks >= 8:   # 8 × 0.05s = 0.4s standstill
                self._aligned_ticks = 0
                if self._push_pending:
                    self._push_pending = False
                    self.state = PUSHING
                else:
                    self.state = DRIVING
            return

        self._aligned_ticks = 0   # reset if heading drifts out

        # Trapezoidal: slows as heading approaches target
        speed = min(MAX_ANGULAR, math.sqrt(2.0 * ANG_DECEL * abs(err)))
        msg   = Twist()
        msg.linear.x  = 0.0          # ← strictly zero
        msg.angular.z = math.copysign(speed, err)
        self.cmd_pub.publish(msg)

    # ── DRIVING: pure linear, zero angular ────────────────────────────────────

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

        # Trapezoidal: slows as robot approaches waypoint
        speed = min(MAX_LINEAR, math.sqrt(2.0 * LIN_DECEL * dist))
        msg   = Twist()
        msg.linear.x  = speed
        msg.angular.z = 0.0          # ← strictly zero
        self.cmd_pub.publish(msg)

    # ── PUSHING: pure linear into block ───────────────────────────────────────

    def _start_push(self):
        # Always push in a cardinal direction — never diagonal
        # Direction determined by which axis needs more movement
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
        # Check only the axis being pushed
        if self.target_yaw == EAST or self.target_yaw == WEST:
            done = snap(self.bx) >= self.push_goal_x
        else:
            done = snap(self.by) >= self.push_goal_y

        if done:
            self.get_logger().info(
                f'  push done  block=({self.bx:.2f},{self.by:.2f})')
            self._stop()
            self.state = IDLE
            return

        msg = Twist()
        msg.linear.x  = MAX_LINEAR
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