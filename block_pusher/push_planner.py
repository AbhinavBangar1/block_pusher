#!/usr/bin/env python3
"""
push_planner.py — grid-constrained block pusher (final)

Movement rules:
  - Robot moves only along grid edges
  - Robot rotates only at integer intersections
  - Only 4 headings: EAST(0), NORTH(pi/2), WEST(pi), SOUTH(-pi/2)
  - Trapezoidal velocity profile: no overshoot, no braking hacks
  - Perpendicular drift correction if block drifts > 0.15m off grid line
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelStates
import math

# ── Robot limits ─────────────────────────────────────────────────────────────
MAX_LINEAR       = 0.15    # m/s
MAX_ANGULAR      = 2.0     # rad/s

# ── Velocity profile ─────────────────────────────────────────────────────────
# v = min(MAX_LINEAR, sqrt(2 * DECEL * dist))
# Robot naturally slows to near-zero as it approaches waypoint
LIN_DECEL        = 0.15    # m/s² — lower = slower approach, less overshoot
ANG_DECEL        = 2.0     # rad/s²

# ── Grid / planner config ─────────────────────────────────────────────────────
BLOCK_MODEL      = 'block'
TARGET_X         = 7
TARGET_Y         = 7

INTERSECTION_TOL = 0.10    # m — must be this close to integer to rotate
WAYPOINT_TOL     = 0.06    # m — waypoint reached threshold (tight, arrived slow)
HEADING_TOL      = 0.08    # rad (~1.1°) — aligned threshold
PUSH_TOL         = 0.40    # m — block moved enough to count as pushed 1 cell
DRIFT_TOL        = 0.15    # m — perpendicular drift needing correction

# Lateral grid-lock gain (keeps robot on grid line during straight moves)
LOCK_GAIN        = 1.2

# ── 4 legal headings ─────────────────────────────────────────────────────────
EAST  =  0.0
NORTH =  math.pi / 2.0
WEST  =  math.pi
SOUTH = -math.pi / 2.0

# ── States ────────────────────────────────────────────────────────────────────
IDLE     = 'IDLE'
ROTATING = 'ROTATING'
MOVING   = 'MOVING'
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
        self.create_subscription(Odometry,    '/odom',         self._odom_cb,  10)
        self.create_subscription(ModelStates, '/model_states', self._model_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # ── Pose ──────────────────────────────────────────────────────────────
        self.rx = self.ry = self.ryaw = None
        self.bx = self.by = None

        # ── State machine ─────────────────────────────────────────────────────
        self.state         = IDLE
        self.waypoints     = []
        self.target_x      = None
        self.target_y      = None
        self.target_yaw    = None
        self.push_goal_x   = None
        self.push_goal_y   = None
        self.then_push     = False
        self._push_pending = False

        # Locked grid line value — set ONCE when rotation completes
        # never recalculated mid-segment
        self._locked_grid_val = None

        self.create_timer(0.05, self._control_loop)
        self.create_timer(1.0,  self._print_pos)
        self.get_logger().info('PushPlanner ready (final)...')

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

    def _print_pos(self):
        if self.rx is None or self.bx is None:
            self.get_logger().info('Waiting for poses...')
            return
        self.get_logger().info(
            f'[{self.state:10s}] '
            f'robot=({self.rx:5.2f},{self.ry:5.2f}) '
            f'yaw={math.degrees(self.ryaw):6.1f}°  '
            f'block=({self.bx:5.2f},{self.by:5.2f})'
        )

    # ── Control loop (20 Hz) ──────────────────────────────────────────────────

    def _control_loop(self):
        if self.rx is None or self.bx is None:
            return
        if   self.state == IDLE:     self._do_idle()
        elif self.state == ROTATING: self._do_rotate()
        elif self.state == MOVING:   self._do_move()
        elif self.state == PUSHING:  self._do_push()
        elif self.state == DONE:     self._stop()

    # ── IDLE ──────────────────────────────────────────────────────────────────

    def _do_idle(self):
        bxi = snap(self.bx)
        byi = snap(self.by)

        if bxi < TARGET_X:
            # Check perpendicular (Y) drift before pushing in X
            y_drift = abs(self.by - byi)
            if y_drift >= DRIFT_TOL:
                self.get_logger().info(
                    f'Y drift={y_drift:.2f}m >= {DRIFT_TOL}m — correcting first')
                self._plan_drift_correction(bxi, byi, axis='y')
                return

            self.push_goal_x = bxi + 1
            self.push_goal_y = byi
            self.get_logger().info(
                f'Task: push +X  block=({bxi},{byi})  '
                f'approach=({bxi-1},{byi})')
            self._go_to(bxi - 1, byi, then_push=True)

        elif byi < TARGET_Y:
            # Check perpendicular (X) drift before pushing in Y
            x_drift = abs(self.bx - bxi)
            if x_drift >= DRIFT_TOL:
                self.get_logger().info(
                    f'X drift={x_drift:.2f}m >= {DRIFT_TOL}m — correcting first')
                self._plan_drift_correction(bxi, byi, axis='x')
                return

            self.push_goal_x = bxi
            self.push_goal_y = byi + 1
            self.get_logger().info(
                f'Task: push +Y  block=({bxi},{byi})  '
                f'approach=({bxi},{byi-1})')
            self._go_to(bxi, byi - 1, then_push=True)

        else:
            self.get_logger().info('Block at target — DONE!')
            self.state = DONE

    # ── Drift correction ──────────────────────────────────────────────────────

    def _plan_drift_correction(self, bxi, byi, axis):
        """
        Push block back onto the grid line along the perpendicular axis.

        axis='y': block drifted in Y while we were pushing in X
                  → push block in -Y or +Y to snap it to byi
        axis='x': block drifted in X while we were pushing in Y
                  → push block in -X or +X to snap it to bxi
        """
        if axis == 'y':
            # Drift in Y — need to push in Y direction
            # Determine direction: push toward nearest integer Y
            if self.by > byi:
                # Block drifted north — push it south (approach from north)
                self.push_goal_x = bxi
                self.push_goal_y = byi          # push back to integer Y
                approach_x = bxi
                approach_y = byi + 1            # approach from north
            else:
                # Block drifted south — push it north (approach from south)
                self.push_goal_x = bxi
                self.push_goal_y = byi          # push back to integer Y
                approach_x = bxi
                approach_y = byi - 1            # approach from south

        else:
            # Drift in X
            if self.bx > bxi:
                self.push_goal_x = bxi
                self.push_goal_y = byi
                approach_x = bxi + 1
                approach_y = byi
            else:
                self.push_goal_x = bxi
                self.push_goal_y = byi
                approach_x = bxi - 1
                approach_y = byi

        self.get_logger().info(
            f'  correction approach=({approach_x},{approach_y})  '
            f'goal=({self.push_goal_x},{self.push_goal_y})')
        self._go_to(approach_x, approach_y, then_push=True)

    # ── Path builder ──────────────────────────────────────────────────────────

    def _go_to(self, gx, gy, then_push=False):
        """
        Build integer grid waypoints from current robot position to (gx, gy).
        Strategy: X-first then Y.
        """
        self.then_push = then_push
        self.waypoints = []
        rx_i = snap(self.rx)
        ry_i = snap(self.ry)

        # Walk X
        x = rx_i
        while x != gx:
            x += 1 if gx > x else -1
            self.waypoints.append((x, ry_i))

        # Walk Y
        y = ry_i
        while y != gy:
            y += 1 if gy > y else -1
            self.waypoints.append((gx, y))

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

        dx = nx - snap(self.rx)
        dy = ny - snap(self.ry)

        if   dx > 0: self.target_yaw = EAST
        elif dx < 0: self.target_yaw = WEST
        elif dy > 0: self.target_yaw = NORTH
        else:        self.target_yaw = SOUTH

        self.get_logger().info(
            f'  → ({nx},{ny})  heading={math.degrees(self.target_yaw):.0f}°')
        self._locked_grid_val = None
        self.state = ROTATING

    # ── ROTATING ─────────────────────────────────────────────────────────────
    #
    # Trapezoidal angular profile:
    #   ω = min(MAX_ANGULAR, sqrt(2 × ANG_DECEL × |err|))
    #
    # This naturally slows rotation as heading approaches target.
    # Robot arrives aligned without oscillation, no settle ticks needed.
    # ─────────────────────────────────────────────────────────────────────────

    def _do_rotate(self):
        at_x = abs(self.rx - round(self.rx)) < INTERSECTION_TOL
        at_y = abs(self.ry - round(self.ry)) < INTERSECTION_TOL

        if not (at_x and at_y):
            # Not at intersection — drive directly to the target waypoint
            # using the same trapezoidal profile as MOVING
            tx   = float(self.target_x)
            ty   = float(self.target_y)
            dx   = tx - self.rx
            dy   = ty - self.ry
            dist = math.hypot(dx, dy)

            if dist < WAYPOINT_TOL:
                self._stop()
                return

            # Point toward target intersection and drive
            desired = math.atan2(dy, dx)
            err     = wrap(desired - self.ryaw)
            speed   = min(MAX_LINEAR, math.sqrt(2.0 * LIN_DECEL * dist))

            msg = Twist()
            if abs(err) > 0.15:
                msg.angular.z = math.copysign(
                    min(MAX_ANGULAR, math.sqrt(2.0 * ANG_DECEL * abs(err))), err)
                msg.linear.x  = 0.0
            else:
                msg.linear.x  = speed
                msg.angular.z = math.copysign(
                    min(MAX_ANGULAR, math.sqrt(2.0 * ANG_DECEL * abs(err))), err)
            self.cmd_pub.publish(msg)
            return

        err = wrap(self.target_yaw - self.ryaw)

        if abs(err) < HEADING_TOL:
            self._stop()
            # Lock the grid line value NOW before any movement
            if self.target_yaw in (EAST, WEST):
                self._locked_grid_val = round(self.ry)
            else:
                self._locked_grid_val = round(self.rx)

            if self._push_pending:
                self._push_pending = False
                self.state = PUSHING
            else:
                self.state = MOVING
            return

        # Trapezoidal: slow down as err → 0
        speed = math.sqrt(2.0 * ANG_DECEL * abs(err))
        speed = min(speed, MAX_ANGULAR)
        msg   = Twist()
        msg.angular.z = math.copysign(speed, err)
        self.cmd_pub.publish(msg)

    # ── MOVING ────────────────────────────────────────────────────────────────
    #
    # Trapezoidal linear profile:
    #   v = min(MAX_LINEAR, sqrt(2 × LIN_DECEL × dist))
    #
    # Robot arrives at waypoint barely moving — no overshoot, no momentum.
    # Grid lock uses _locked_grid_val (fixed at rotation complete).
    # ─────────────────────────────────────────────────────────────────────────

    def _do_move(self):
        tx   = float(self.target_x)
        ty   = float(self.target_y)
        dx   = tx - self.rx
        dy   = ty - self.ry
        dist = math.hypot(dx, dy)

        if dist < WAYPOINT_TOL:
            self.get_logger().info(f'  reached ({self.target_x},{self.target_y})')
            self._stop()
            self._next_waypoint()
            return

        # Trapezoidal speed — naturally near-zero at waypoint
        speed = math.sqrt(2.0 * LIN_DECEL * dist)
        speed = min(speed, MAX_LINEAR)

        msg = Twist()
        msg.linear.x = speed

        # Grid-lock: correct drift off the locked grid line
        if self.target_yaw in (EAST, WEST):
            y_err = float(self._locked_grid_val) - self.ry
            sign  = 1.0 if self.target_yaw == EAST else -1.0
            msg.angular.z = max(min(sign * LOCK_GAIN * y_err,
                                    MAX_ANGULAR), -MAX_ANGULAR)
        else:
            x_err = float(self._locked_grid_val) - self.rx
            sign  = -1.0 if self.target_yaw == NORTH else 1.0
            msg.angular.z = max(min(sign * LOCK_GAIN * x_err,
                                    MAX_ANGULAR), -MAX_ANGULAR)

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
            f'  push heading={math.degrees(self.target_yaw):.0f}°  '
            f'goal=({self.push_goal_x},{self.push_goal_y})')
        self.then_push     = False
        self._push_pending = True
        self.state         = ROTATING

    def _do_push(self):
        # Done when block reaches goal cell
        if self.target_yaw in (EAST, WEST):
            done = snap(self.bx) >= self.push_goal_x
        else:
            done = snap(self.by) >= self.push_goal_y

        if done:
            self.get_logger().info(
                f'  push done. block=({self.bx:.2f},{self.by:.2f})')
            self._stop()
            self.state = IDLE
            return

        # Full speed during push — block needs momentum to move
        msg = Twist()
        msg.linear.x = MAX_LINEAR

        # Lock to block's current snapped grid line
        # (rechecked each tick since block moves)
        if self.target_yaw in (EAST, WEST):
            y_err = float(snap(self.by)) - self.ry
            sign  = 1.0 if self.target_yaw == EAST else -1.0
            msg.angular.z = max(min(sign * LOCK_GAIN * y_err,
                                    MAX_ANGULAR), -MAX_ANGULAR)
        else:
            x_err = float(snap(self.bx)) - self.rx
            sign  = -1.0 if self.target_yaw == NORTH else 1.0
            msg.angular.z = max(min(sign * LOCK_GAIN * x_err,
                                    MAX_ANGULAR), -MAX_ANGULAR)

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







# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist
# from nav_msgs.msg import Odometry
# from gazebo_msgs.msg import ModelStates
# import math

# MAX_LINEAR       = 0.15
# MAX_ANGULAR      = 2.5
# BLOCK_MODEL      = 'block'
# TARGET_X         = 7
# TARGET_Y         = 7
# INTERSECTION_TOL = 0.12
# WAYPOINT_TOL     = 0.12
# HEADING_TOL      = 0.03
# PUSH_TOL         = 0.35

# # FIX: lower gains to kill sine wave oscillation
# ANG_GAIN    = 1.5   # was 2.5 — less aggressive angular correction
# LIN_GAIN    = 1.2
# LOCK_GAIN   = 1.2   # separate gain for grid-line locking

# EAST  =  0.0
# NORTH =  math.pi / 2.0
# WEST  =  math.pi
# SOUTH = -math.pi / 2.0

# IDLE     = 'IDLE'
# ROTATING = 'ROTATING'
# MOVING   = 'MOVING'
# PUSHING  = 'PUSHING'
# DONE     = 'DONE'


# def yaw_from_q(q):
#     siny = 2.0 * (q.w * q.z + q.x * q.y)
#     cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
#     return math.atan2(siny, cosy)


# def wrap(a):
#     while a >  math.pi: a -= 2 * math.pi
#     while a < -math.pi: a += 2 * math.pi
#     return a


# def snap(v):
#     return int(round(v))


# class PushPlanner(Node):

#     def __init__(self):
#         super().__init__('push_planner')
#         self.create_subscription(Odometry,    '/odom',         self._odom_cb,  10)
#         self.create_subscription(ModelStates, '/model_states', self._model_cb, 10)
#         self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

#         self.rx = self.ry = self.ryaw = None
#         self.bx = self.by = None
#         self.state         = IDLE
#         self.waypoints     = []
#         self.target_x      = None
#         self.target_y      = None
#         self.target_yaw    = None
#         self.push_goal_x   = None
#         self.push_goal_y   = None
#         self.then_push     = False
#         self._push_pending = False

#         # FIX: store the locked grid line when a move starts
#         # so it never jumps mid-segment
#         self._locked_grid_val = None

#         self.create_timer(0.05, self._control_loop)
#         self.create_timer(1.0,  self._print_pos)
#         self.get_logger().info('PushPlanner ready (grid-constrained)...')

#     def _odom_cb(self, msg):
#         p = msg.pose.pose.position
#         self.rx   = p.x
#         self.ry   = p.y
#         self.ryaw = yaw_from_q(msg.pose.pose.orientation)

#     def _model_cb(self, msg):
#         for i, name in enumerate(msg.name):
#             if name == BLOCK_MODEL:
#                 self.bx = msg.pose[i].position.x
#                 self.by = msg.pose[i].position.y

#     def _print_pos(self):
#         if self.rx is None or self.bx is None:
#             self.get_logger().info('Waiting for poses...')
#             return
#         self.get_logger().info(
#             f'[{self.state:10s}] '
#             f'robot=({self.rx:5.2f},{self.ry:5.2f}) '
#             f'yaw={math.degrees(self.ryaw):6.1f}°  '
#             f'block=({self.bx:5.2f},{self.by:5.2f})'
#         )

#     def _control_loop(self):
#         if self.rx is None or self.bx is None:
#             return
#         if   self.state == IDLE:     self._do_idle()
#         elif self.state == ROTATING: self._do_rotate()
#         elif self.state == MOVING:   self._do_move()
#         elif self.state == PUSHING:  self._do_push()
#         elif self.state == DONE:     self._stop()

#     # ── IDLE ─────────────────────────────────────────────────────────────────

#     def _do_idle(self):
#         bxi = snap(self.bx)
#         byi = snap(self.by)

#         if bxi < TARGET_X:
#             self.push_goal_x = bxi + 1
#             self.push_goal_y = byi
#             self.get_logger().info(
#                 f'Task: push +X  block=({bxi},{byi})  approach=({bxi-1},{byi})')
#             self._go_to(bxi - 1, byi, then_push=True)

#         elif byi < TARGET_Y:
#             self.push_goal_x = bxi
#             self.push_goal_y = byi + 1
#             self.get_logger().info(
#                 f'Task: push +Y  block=({bxi},{byi})  approach=({bxi},{byi-1})')
#             self._go_to(bxi, byi - 1, then_push=True)

#         else:
#             self.get_logger().info('Block at target — DONE!')
#             self.state = DONE

#     # ── Path builder ─────────────────────────────────────────────────────────

#     def _go_to(self, gx, gy, then_push=False):
#         self.then_push = then_push
#         self.waypoints = []
#         rx_i = snap(self.rx)
#         ry_i = snap(self.ry)

#         x = rx_i
#         while x != gx:
#             x += 1 if gx > x else -1
#             self.waypoints.append((x, ry_i))

#         y = ry_i
#         while y != gy:
#             y += 1 if gy > y else -1
#             self.waypoints.append((gx, y))

#         self.get_logger().info(f'  waypoints: {self.waypoints}')
#         self._next_waypoint()

#     # ── Waypoint executor ────────────────────────────────────────────────────

#     def _next_waypoint(self):
#         if not self.waypoints:
#             if self.then_push:
#                 self._start_push()
#             else:
#                 self.state = IDLE
#             return

#         nx, ny = self.waypoints.pop(0)
#         self.target_x = nx
#         self.target_y = ny

#         dx = nx - snap(self.rx)
#         dy = ny - snap(self.ry)

#         if   dx > 0: self.target_yaw = EAST
#         elif dx < 0: self.target_yaw = WEST
#         elif dy > 0: self.target_yaw = NORTH
#         else:        self.target_yaw = SOUTH

#         self.get_logger().info(
#             f'  → ({nx},{ny})  heading={math.degrees(self.target_yaw):.0f}°')
#         self._locked_grid_val = None   # reset lock, set fresh when MOVING starts
#         self.state = ROTATING

#     # ── ROTATING ─────────────────────────────────────────────────────────────

#     def _do_rotate(self):
#         at_x = abs(self.rx - round(self.rx)) < INTERSECTION_TOL
#         at_y = abs(self.ry - round(self.ry)) < INTERSECTION_TOL

#         if not (at_x and at_y):
#             self._nudge_to_intersection()
#             return

#         err = wrap(self.target_yaw - self.ryaw)
#         if abs(err) < HEADING_TOL:
#             # Publish zero velocity explicitly for 5 ticks (~0.25s) before moving
#             # This lets the robot physically stop spinning before wheels engage
#             self._stop_ticks = getattr(self, '_stop_ticks', 0) + 1
#             self.cmd_pub.publish(Twist())   # hard zero every tick during settle
#             if self._stop_ticks >= 40:
#                 self._stop_ticks = 0
#                 if self.target_yaw in (EAST, WEST):
#                     self._locked_grid_val = round(self.ry)
#                 else:
#                     self._locked_grid_val = round(self.rx)
#                 if self._push_pending:
#                     self._push_pending = False
#                     self.state = PUSHING
#                 else:
#                     self.state = MOVING
#             return

#         # Not yet aligned — reset settle counter and keep rotating
#         self._stop_ticks = 0
#         msg = Twist()
#         msg.angular.z = max(min(ANG_GAIN * err, MAX_ANGULAR), -MAX_ANGULAR)
#         self.cmd_pub.publish(msg)

#     def _nudge_to_intersection(self):
#         ix = round(self.rx)
#         iy = round(self.ry)
#         dx = ix - self.rx
#         dy = iy - self.ry
#         dist = math.hypot(dx, dy)
#         if dist < 0.01:
#             return
#         desired = math.atan2(dy, dx)
#         err = wrap(desired - self.ryaw)
#         msg = Twist()
#         if abs(err) > 0.10:
#             msg.angular.z = max(min(ANG_GAIN * err, MAX_ANGULAR), -MAX_ANGULAR)
#         else:
#             msg.linear.x  = min(0.05, LIN_GAIN * dist)
#             msg.angular.z = max(min(ANG_GAIN * err, MAX_ANGULAR), -MAX_ANGULAR)
#         self.cmd_pub.publish(msg)

#     # ── MOVING ───────────────────────────────────────────────────────────────

#     def _do_move(self):
#         tx   = float(self.target_x)
#         ty   = float(self.target_y)
#         dx   = tx - self.rx
#         dy   = ty - self.ry
#         dist = math.hypot(dx, dy)

#         overshot = False
#         if   self.target_yaw == EAST  and self.rx >= tx - WAYPOINT_TOL: overshot = True
#         elif self.target_yaw == WEST  and self.rx <= tx + WAYPOINT_TOL: overshot = True
#         elif self.target_yaw == NORTH and self.ry >= ty - WAYPOINT_TOL: overshot = True
#         elif self.target_yaw == SOUTH and self.ry <= ty + WAYPOINT_TOL: overshot = True

#         if dist < WAYPOINT_TOL or overshot:
#             # Brake hard — publish zero for several ticks before proceeding
#             self._stop()
#             self._brake_ticks = getattr(self, '_brake_ticks', 0) + 1
#             if self._brake_ticks >= 10:   # 0.5s full stop
#                 self._brake_ticks = 0
#                 self.get_logger().info(
#                     f'  reached ({self.target_x},{self.target_y})'
#                     f'{" (overshoot)" if overshot else ""}')
#                 self._next_waypoint()
#             return
        
#         self._brake_ticks = 0  # reset if robot moves away from target

#         msg = Twist()
#         msg.linear.x = min(MAX_LINEAR, LIN_GAIN * dist)

#         # FIX: use locked grid value (set once at rotation complete)
#         # never recalculates mid-segment — eliminates discontinuous jumps
#         if self.target_yaw in (EAST, WEST):
#             locked_y  = float(self._locked_grid_val)
#             y_err     = locked_y - self.ry
#             sign      = 1.0 if self.target_yaw == EAST else -1.0
#             msg.angular.z = max(min(sign * LOCK_GAIN * y_err, MAX_ANGULAR), -MAX_ANGULAR)
#         else:
#             locked_x  = float(self._locked_grid_val)
#             x_err     = locked_x - self.rx
#             sign      = -1.0 if self.target_yaw == NORTH else 1.0
#             msg.angular.z = max(min(sign * LOCK_GAIN * x_err, MAX_ANGULAR), -MAX_ANGULAR)

#         self.cmd_pub.publish(msg)

#     # ── PUSHING ──────────────────────────────────────────────────────────────

#     def _start_push(self):
#         dx = self.push_goal_x - snap(self.bx)
#         dy = self.push_goal_y - snap(self.by)

#         if   dx > 0: self.target_yaw = EAST
#         elif dx < 0: self.target_yaw = WEST
#         elif dy > 0: self.target_yaw = NORTH
#         else:        self.target_yaw = SOUTH

#         self.get_logger().info(
#             f'  push heading={math.degrees(self.target_yaw):.0f}°  '
#             f'goal=({self.push_goal_x},{self.push_goal_y})')
#         self.then_push     = False
#         self._push_pending = True
#         self.state         = ROTATING

#     def _do_push(self):
#         if self.target_yaw in (EAST, WEST):
#             done = snap(self.bx) >= self.push_goal_x
#         else:
#             done = snap(self.by) >= self.push_goal_y

#         if done:
#             self.get_logger().info(
#                 f'  push done. block=({self.bx:.2f},{self.by:.2f})')
#             self._stop()
#             self.state = IDLE
#             return

#         msg = Twist()
#         msg.linear.x = MAX_LINEAR

#         # During push lock to block's grid line
#         if self.target_yaw in (EAST, WEST):
#             locked_y  = float(snap(self.by))
#             y_err     = locked_y - self.ry
#             sign      = 1.0 if self.target_yaw == EAST else -1.0
#             msg.angular.z = max(min(sign * LOCK_GAIN * y_err, MAX_ANGULAR), -MAX_ANGULAR)
#         else:
#             locked_x  = float(snap(self.bx))
#             x_err     = locked_x - self.rx
#             sign      = -1.0 if self.target_yaw == NORTH else 1.0
#             msg.angular.z = max(min(sign * LOCK_GAIN * x_err, MAX_ANGULAR), -MAX_ANGULAR)

#         self.cmd_pub.publish(msg)

#     def _stop(self):
#         self.cmd_pub.publish(Twist())


# def main():
#     rclpy.init()
#     node = PushPlanner()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()


# if __name__ == '__main__':
#     main()
