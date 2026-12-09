#!/usr/bin/env python3
"""
Driving decisions for the lidar random drive. Pure logic: no hardware
imports, so the simulator (sim_test.py) runs exactly this code.

    ctrl = DriveController()
    vx, vz = ctrl.step(now, dt, points)   # points = [(robot_angle_deg, dist_m)]

Robot frame: angle 0 = front, +90 = left, -90 = right. x forward, y left.
Lidar distances are measured from the LIDAR CENTRE.

States:
  DRIVE   random STRAIGHT / LEFT / RIGHT segments, slowing near obstacles.
          HOME instead of a random segment when the car has wandered
          more than HOME_RADIUS from where it started (keeps it in the
          drone's view).
  AVOID   stopped, turning in place toward the more open side until the
          path ahead has stayed clear for CLEAR_HOLD seconds
  BACKUP  too close to turn safely: reverse slowly, then AVOID
  DONE    could not find a way out -> stopped (main program ends the run)

Every tunable number is below.
"""

import math
import random

# ---------------- Footprint (from the LIDAR CENTRE) ----------------
# The outermost edges of the car INCLUDING the landing platform.
# If the platform sticks out past the car, put the platform's edges here:
# every stop / slow / turn distance below moves with these numbers.
# MEASURE: lidar centre -> front edge, -> rear edge, -> left (or right) edge.
BODY_FRONT = 0.15          # m
BODY_REAR = 0.15           # m
BODY_HALF_WIDTH = 0.13     # m

SIDE_MARGIN = 0.05         # m, extra width on each side of the path corridor
TURN_WIDEN = 0.08          # m, corridor widened on the inside of a turn
LOOKAHEAD = 2.0            # m, ignore corridor points further than this

# ---------------- Gaps (from the car's EDGE, not the lidar) ----------------
SLOW_GAP = 0.65            # start slowing down
STOP_GAP = 0.25            # stop and turn away (AVOID)
CLEAR_GAP = 0.45           # path counts as clear again
EMERGENCY_GAP = 0.13       # cut forward speed to 0 instantly (no ramp)
BACKUP_GAP = 0.10          # closer than this -> back up before turning
BACKUP_DONE_GAP = 0.17     # stop backing up once the front gap is this big
REAR_CLEAR_GAP = 0.20      # need this much room behind to back up
REAR_STOP_GAP = 0.10       # stop backing up if the rear gap gets this small
SIDE_CAUTION_GAP = 0.27    # don't turn toward a side with less room than this
SWING_MARGIN = 0.05        # no gentle turn while the side the rear swings toward
                           # is closer than turn-room + this
TURN_CLEARANCE = 0.05      # turning in place needs this much room around the
                           # corners of the car/platform, else back up first

SIDE_MIN_ANGLE = 30        # deg, side sectors (choose avoid direction,
SIDE_MAX_ANGLE = 100       #      veto random turns)

# ---------------- Speeds ----------------
FORWARD_SPEED = 0.16       # m/s  (2x random_drive.py's 0.08). Override: --speed
TURN_RATE = 0.30           # rad/s (2x 0.15, so turns keep the same shape)
AVOID_TURN_RATE = 0.40     # rad/s, turn in place while avoiding
BACKUP_SPEED = 0.05        # m/s
MIN_DRIVE_SPEED = 0.03     # m/s, slower than this the motors stall/stutter

# ---------------- Smoothness ----------------
LIN_ACCEL = 0.10           # m/s^2 speeding up
LIN_DECEL = 0.40           # m/s^2 slowing down (braking is faster)
ANG_ACCEL = 0.80           # rad/s^2

# ---------------- Timing ----------------
MIN_DURATION = 2.0         # s, random segment length
MAX_DURATION = 4.0
CLEAR_HOLD = 0.25          # s, front must stay clear this long to leave AVOID
POST_AVOID_MIN = 1.5       # s, forced STRAIGHT after an avoid
POST_AVOID_MAX = 2.5
AVOID_DIR_TIMEOUT = 8.0    # s per direction; try the other side once
BACKUP_MAX_TIME = 1.5      # s

# ---------------- Stay near the start (for the drone) ----------------
# Position is estimated from the commanded speeds (no sensor), so it is
# approximate: good for "don't wander off", not for exact positions.
HOME_RADIUS = 1.5          # m, beyond this the car steers back. 0 = off
HOME_RETURN_RADIUS = 0.7   # m, back to random driving once inside this
HOME_TURN_RATE = 0.30      # rad/s, max turn rate while steering home
HOME_GAIN = 0.8            # rad/s per rad of heading error
HOME_TURN_SPEED = 0.05     # m/s, slow down while turning around (tighter turn)

# Straight is more likely than turning
DIRECTIONS = [
    ("STRAIGHT", 0.0),
    ("STRAIGHT", 0.0),
    ("LEFT", TURN_RATE),
    ("RIGHT", -TURN_RATE),
]

INF = float("inf")


class Geometry(object):
    """All distances from the lidar centre, derived from footprint + gaps."""

    def __init__(self, front=None, rear=None, half_width=None):
        self.front = BODY_FRONT if front is None else front
        self.rear = BODY_REAR if rear is None else rear
        self.half_width = BODY_HALF_WIDTH if half_width is None else half_width
        f, r, w = self.front, self.rear, self.half_width
        self.slow = f + SLOW_GAP
        self.stop = f + STOP_GAP
        self.clear = f + CLEAR_GAP
        self.emergency = f + EMERGENCY_GAP
        self.backup = f + BACKUP_GAP
        self.backup_done = f + BACKUP_DONE_GAP
        self.rear_clear = r + REAR_CLEAR_GAP
        self.rear_stop = r + REAR_STOP_GAP
        self.side_caution = w + SIDE_CAUTION_GAP
        # farthest corner from the lidar: what sweeps around when turning
        self.turn_room = math.hypot(max(f, r), w) + TURN_CLEARANCE
        self.corridor = w + SIDE_MARGIN

    def describe(self):
        return ("footprint front {:.2f} rear {:.2f} half-width {:.2f} m | from lidar: "
                "slow {:.2f} stop {:.2f} clear {:.2f} emergency {:.2f} backup {:.2f} "
                "side-caution {:.2f} turn-room {:.2f}".format(
                    self.front, self.rear, self.half_width, self.slow, self.stop,
                    self.clear, self.emergency, self.backup, self.side_caution,
                    self.turn_room))


def _approach(cur, target, up_rate, down_rate, dt):
    """Move cur toward target; up_rate when |speed| grows, down_rate when it shrinks."""
    if target == cur:
        return cur
    growing = abs(target) > abs(cur) and (cur == 0 or (target > 0) == (cur > 0))
    rate = up_rate if growing else down_rate
    step = rate * dt
    if target > cur:
        return min(target, cur + step)
    return max(target, cur - step)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Sensed(object):
    """Distances the controller cares about (all from lidar centre)."""

    def __init__(self):
        self.front = INF    # nearest point in the car-wide corridor ahead
        self.rear = INF     # nearest point in the corridor behind
        self.left = INF     # nearest point in the left sector (30..100 deg)
        self.right = INF    # nearest point in the right sector
        self.nearest = INF  # nearest point in any direction
        self.left_wide = INF   # left side incl. the rear quarter (30..150 deg)
        self.right_wide = INF  # (the rear corner swings out there when turning)


def sense(points, geo, turn_vz=0.0):
    s = Sensed()
    half = geo.corridor
    # widen the corridor on the inside of the turn the car is making
    left_half = half + (TURN_WIDEN if turn_vz > 0.01 else 0.0)
    right_half = half + (TURN_WIDEN if turn_vz < -0.01 else 0.0)
    for angle, dist in points:
        if dist < s.nearest:
            s.nearest = dist
        a = math.radians(angle)
        x = dist * math.cos(a)
        y = dist * math.sin(a)
        if 0.0 < x <= LOOKAHEAD and -right_half <= y <= left_half:
            if dist < s.front:
                s.front = dist
        elif -LOOKAHEAD <= x < 0.0 and -half <= y <= half:
            if dist < s.rear:
                s.rear = dist
        if SIDE_MIN_ANGLE <= angle <= SIDE_MAX_ANGLE:
            if dist < s.left:
                s.left = dist
        elif -SIDE_MAX_ANGLE <= angle <= -SIDE_MIN_ANGLE:
            if dist < s.right:
                s.right = dist
        if SIDE_MIN_ANGLE <= angle <= 150 and dist < s.left_wide:
            s.left_wide = dist
        elif -150 <= angle <= -SIDE_MIN_ANGLE and dist < s.right_wide:
            s.right_wide = dist
    return s


class DriveController(object):

    def __init__(self, rng=None, log=print, geometry=None, home_radius=None,
                 speed=None):
        self.rng = rng or random.Random()
        # cruise speed; the random turn rate scales with it so turns keep
        # the same shape at any speed
        self.forward_speed = FORWARD_SPEED if speed is None else speed
        self.turn_scale = self.forward_speed / FORWARD_SPEED
        self.log = log
        self.geo = geometry or Geometry()
        self.home_radius = HOME_RADIUS if home_radius is None else home_radius
        self.state = "DRIVE"
        self.vx = 0.0           # last output (after ramps)
        self.vz = 0.0
        self.segment = "STRAIGHT"
        self.segment_vz = 0.0
        self.segment_end = None
        self.forced_straight = False
        self.homing = False
        self.home_dir = 0
        self.home_err = 0.0
        self.avoid_dir = 1
        self.avoid_start = 0.0
        self.avoid_tries = 0
        self.backed_up = False
        self.clear_since = None
        self.backup_start = 0.0
        self.obstacle_count = 0
        self.done = False
        self.sensed = Sensed()
        # estimated position relative to the start (x forward at start, y left)
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

    def home_distance(self):
        return math.hypot(self.x, self.y)

    # ---------- helpers ----------
    def _new_segment(self, now, forced_straight=False):
        self.forced_straight = forced_straight
        if forced_straight:
            self.segment, self.segment_vz = "STRAIGHT", 0.0
            duration = self.rng.uniform(POST_AVOID_MIN, POST_AVOID_MAX)
        else:
            self.segment, self.segment_vz = self.rng.choice(DIRECTIONS)
            self.segment_vz *= self.turn_scale
            duration = self.rng.uniform(MIN_DURATION, MAX_DURATION)
        self.segment_end = now + duration
        self.log("{} for {:.1f} seconds".format(self.segment, duration))

    def _start_avoid(self, now, s):
        if s.left > s.right:
            self.avoid_dir = 1
        elif s.right > s.left:
            self.avoid_dir = -1
        else:
            self.avoid_dir = self.rng.choice((1, -1))
        self.state = "AVOID"
        self.avoid_start = now
        self.avoid_tries = 1
        self.clear_since = None
        self.log("OBSTACLE {:.2f} m ahead -> turning {}".format(
            s.front, "LEFT" if self.avoid_dir > 0 else "RIGHT"))

    def _start_backup(self, now, why):
        self.state = "BACKUP"
        self.backup_start = now
        self.backed_up = True
        self.log("{} -> backing up".format(why))

    def _turn_side_blocked(self, vz, s):
        g = self.geo
        # toward a close side, or with something close on the OTHER side,
        # where the rear corner swings out during the turn
        swing = g.turn_room + SWING_MARGIN
        return ((vz > 0 and (s.left < g.side_caution or s.right_wide < swing)) or
                (vz < 0 and (s.right < g.side_caution or s.left_wide < swing)))

    def fault_stop(self):
        """Lidar fault: stop at once (no ramp). Never drive blind."""
        self.vx = 0.0
        self.vz = 0.0
        return 0.0, 0.0

    # ---------- main entry ----------
    def step(self, now, dt, points):
        if self.segment_end is None:
            self._new_segment(now)

        g = self.geo
        s = sense(points, g, self.vz)
        self.sensed = s
        target_vx, target_vz = self._decide(now, s)

        # Emergency: something right in front -> no ramp, cut forward speed.
        if s.front < g.emergency and self.vx > 0:
            self.vx = 0.0
        if s.rear < g.rear_stop and self.vx < 0:
            self.vx = 0.0

        vx = _approach(self.vx, target_vx, LIN_ACCEL, LIN_DECEL, dt)
        # don't creep below the stall speed when we actually want to move
        if target_vx > 0 and 0 <= vx < MIN_DRIVE_SPEED:
            vx = min(MIN_DRIVE_SPEED, target_vx)
        vz = _approach(self.vz, target_vz, ANG_ACCEL, ANG_ACCEL, dt)

        # dead-reckoning position (approximate)
        mid = self.th + vz * dt / 2.0
        self.x += vx * math.cos(mid) * dt
        self.y += vx * math.sin(mid) * dt
        self.th = _wrap(self.th + vz * dt)

        self.vx, self.vz = vx, vz
        return vx, vz

    def _drive_turn(self, now, s):
        """Turn rate while driving: home steering or the random segment."""
        if self.home_radius > 0:
            d = self.home_distance()
            if not self.homing and d > self.home_radius:
                self.homing = True
                self.log("{:.1f} m from start -> heading back".format(d))
            elif self.homing and d < min(HOME_RETURN_RADIUS, 0.5 * self.home_radius):
                self.homing = False
                self.log("Back near start")
                self._new_segment(now)
        if now >= self.segment_end:
            self._new_segment(now)
        if self.homing and not self.forced_straight:
            self.segment = "HOME"
            err = _wrap(math.atan2(-self.y, -self.x) - self.th)
            self.home_err = err
            if abs(err) > math.radians(150):
                # home is behind: either way works, so turn toward the more
                # open side, and keep that direction until roughly facing home
                if self.home_dir == 0:
                    self.home_dir = 1 if s.left >= s.right else -1
                vz = self.home_dir * HOME_TURN_RATE
            else:
                self.home_dir = 0
                vz = max(-HOME_TURN_RATE, min(HOME_TURN_RATE, HOME_GAIN * err))
                # short way blocked by something beside us and home is well
                # behind: go the long way round instead of driving further off
                if (abs(err) > math.radians(90) and self._turn_side_blocked(vz, s)
                        and not self._turn_side_blocked(-vz, s)):
                    self.home_dir = -1 if vz > 0 else 1
                    vz = self.home_dir * HOME_TURN_RATE
        else:
            self.home_dir = 0
            self.home_err = 0.0
            vz = self.segment_vz
        # don't turn into a nearby wall; cancel an ongoing turn too
        if vz != 0.0 and self._turn_side_blocked(vz, s):
            if self.segment in ("LEFT", "RIGHT"):
                self.log("{} vetoed: side too close".format(self.segment))
                self.segment, self.segment_vz = "STRAIGHT", 0.0
            vz = 0.0
        return vz

    def _decide(self, now, s):
        g = self.geo
        if self.state == "DONE":
            return 0.0, 0.0

        if self.state == "DRIVE":
            if s.front < g.stop:
                self.obstacle_count += 1
                self.backed_up = False
                if s.front < g.backup and s.rear > g.rear_clear:
                    self._start_backup(now, "TOO CLOSE ({:.2f} m)".format(s.front))
                else:
                    self._start_avoid(now, s)
            else:
                vz = self._drive_turn(now, s)
                f = (s.front - g.stop) / (g.slow - g.stop)
                f = max(0.0, min(1.0, f))
                speed = MIN_DRIVE_SPEED + (self.forward_speed - MIN_DRIVE_SPEED) * f
                if self.segment == "HOME" and abs(self.home_err) > math.radians(60):
                    speed = min(speed, HOME_TURN_SPEED)
                return speed, vz

        if self.state == "BACKUP":
            room_ok = s.front >= g.backup_done and s.nearest >= g.turn_room
            if (now - self.backup_start > BACKUP_MAX_TIME or room_ok
                    or s.rear < g.rear_stop):
                self._start_avoid(now, s)
            else:
                return -BACKUP_SPEED, 0.0

        # AVOID
        if s.front > g.clear:
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since >= CLEAR_HOLD:
                self.log("Path clear")
                self.state = "DRIVE"
                self._new_segment(now, forced_straight=True)
                return 0.0, 0.0
        else:
            self.clear_since = None

        if now - self.avoid_start > AVOID_DIR_TIMEOUT:
            if self.avoid_tries < 2:
                self.avoid_dir = -self.avoid_dir
                self.avoid_start = now
                self.avoid_tries += 1
                self.backed_up = False
                self.log("No way out, trying the other direction")
            else:
                self.log("Could not find a clear path")
                self.state = "DONE"
                self.done = True
                return 0.0, 0.0

        # brake to a stop before turning in place
        if abs(self.vx) > 0.01:
            return 0.0, 0.0
        # corners of the car/platform would hit something while turning:
        # back up first (once per try) if there is room behind
        if (s.nearest < g.turn_room and not self.backed_up
                and s.rear > g.rear_clear and abs(self.vz) < 0.05):
            self._start_backup(now, "No room to turn ({:.2f} m)".format(s.nearest))
            return -BACKUP_SPEED, 0.0
        return 0.0, self.avoid_dir * AVOID_TURN_RATE
