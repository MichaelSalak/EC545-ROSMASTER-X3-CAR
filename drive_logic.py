#!/usr/bin/env python3
"""
Driving decisions for the lidar random drive. Pure logic: no hardware
imports, so the simulator (sim_test.py) runs exactly this code.

    ctrl = DriveController()
    vx, vz = ctrl.step(now, dt, points)   # points = [(robot_angle_deg, dist_m)]

Robot frame: angle 0 = front, +90 = left, -90 = right. x forward, y left.
All distances are measured from the LIDAR CENTRE (not the bumper).

States:
  DRIVE   random STRAIGHT / LEFT / RIGHT segments, slowing near obstacles
  AVOID   stopped, turning in place toward the more open side until the
          path ahead has stayed clear for CLEAR_HOLD seconds
  BACKUP  too close to turn safely: reverse slowly, then AVOID
  DONE    could not find a way out -> stopped (main program ends the run)

Every tunable number is below.
"""

import math
import random

# ---------------- Car geometry ----------------
CAR_HALF_WIDTH = 0.13      # m, MEASURE THE CAR (guess)
SIDE_MARGIN = 0.05         # m, extra width added to each side of the corridor
TURN_WIDEN = 0.08          # m, corridor widened on the inside of a turn
LOOKAHEAD = 2.0            # m, ignore corridor points further than this

# ---------------- Speeds ----------------
FORWARD_SPEED = 0.08       # m/s  (same as random_drive.py)
TURN_RATE = 0.15           # rad/s (same as random_drive.py)
AVOID_TURN_RATE = 0.40     # rad/s, turn in place while avoiding
BACKUP_SPEED = 0.05        # m/s
MIN_DRIVE_SPEED = 0.03     # m/s, slower than this the motors stall/stutter

# ---------------- Distances (from lidar centre) ----------------
SLOW_DISTANCE = 0.80       # start slowing down
STOP_DISTANCE = 0.40       # stop and AVOID
CLEAR_DISTANCE = 0.60      # path counts as clear again
EMERGENCY_DISTANCE = 0.28  # cut forward speed to 0 instantly (no ramp)
BACKUP_DISTANCE = 0.25     # closer than this -> back up before turning
BACKUP_DONE_DISTANCE = 0.32  # stop backing up once front is this far
REAR_CLEAR_DISTANCE = 0.35   # need this much room behind to back up
REAR_STOP_DISTANCE = 0.25    # stop backing up if rear gets this close
SIDE_CAUTION = 0.40        # don't turn toward a side closer than this
SIDE_MIN_ANGLE = 30        # deg, side sectors (choose avoid direction,
SIDE_MAX_ANGLE = 100       #      veto random turns)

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

# Straight is more likely than turning
DIRECTIONS = [
    ("STRAIGHT", 0.0),
    ("STRAIGHT", 0.0),
    ("LEFT", TURN_RATE),
    ("RIGHT", -TURN_RATE),
]

INF = float("inf")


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


class Sensed(object):
    """Distances the controller cares about (all from lidar centre)."""

    def __init__(self):
        self.front = INF   # nearest point in the car-wide corridor ahead
        self.rear = INF    # nearest point in the corridor behind
        self.left = INF    # nearest point in the left sector (30..100 deg)
        self.right = INF   # nearest point in the right sector


def sense(points, turn_vz=0.0):
    s = Sensed()
    half = CAR_HALF_WIDTH + SIDE_MARGIN
    # widen the corridor on the inside of the turn the car is making
    left_half = half + (TURN_WIDEN if turn_vz > 0.01 else 0.0)
    right_half = half + (TURN_WIDEN if turn_vz < -0.01 else 0.0)
    for angle, dist in points:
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
    return s


class DriveController(object):

    def __init__(self, rng=None, log=print):
        self.rng = rng or random.Random()
        self.log = log
        self.state = "DRIVE"
        self.vx = 0.0           # last output (after ramps)
        self.vz = 0.0
        self.segment = "STRAIGHT"
        self.segment_vz = 0.0
        self.segment_end = None
        self.avoid_dir = 1
        self.avoid_start = 0.0
        self.avoid_tries = 0
        self.clear_since = None
        self.backup_start = 0.0
        self.obstacle_count = 0
        self.done = False
        self.sensed = Sensed()

    # ---------- helpers ----------
    def _new_segment(self, now, forced_straight=False):
        if forced_straight:
            self.segment, self.segment_vz = "STRAIGHT", 0.0
            duration = self.rng.uniform(POST_AVOID_MIN, POST_AVOID_MAX)
        else:
            self.segment, self.segment_vz = self.rng.choice(DIRECTIONS)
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

    def _turn_side_blocked(self, vz, s):
        return (vz > 0 and s.left < SIDE_CAUTION) or (vz < 0 and s.right < SIDE_CAUTION)

    def fault_stop(self):
        """Lidar fault: stop at once (no ramp). Never drive blind."""
        self.vx = 0.0
        self.vz = 0.0
        return 0.0, 0.0

    # ---------- main entry ----------
    def step(self, now, dt, points):
        if self.segment_end is None:
            self._new_segment(now)

        s = sense(points, self.vz)
        self.sensed = s
        target_vx, target_vz = self._decide(now, s)

        # Emergency: something right in front -> no ramp, cut forward speed.
        if s.front < EMERGENCY_DISTANCE and self.vx > 0:
            self.vx = 0.0
        if s.rear < REAR_STOP_DISTANCE and self.vx < 0:
            self.vx = 0.0

        vx = _approach(self.vx, target_vx, LIN_ACCEL, LIN_DECEL, dt)
        # don't creep below the stall speed when we actually want to move
        if target_vx > 0 and 0 <= vx < MIN_DRIVE_SPEED:
            vx = min(MIN_DRIVE_SPEED, target_vx)
        vz = _approach(self.vz, target_vz, ANG_ACCEL, ANG_ACCEL, dt)

        self.vx, self.vz = vx, vz
        return vx, vz

    def _decide(self, now, s):
        if self.state == "DONE":
            return 0.0, 0.0

        if self.state == "DRIVE":
            if s.front < STOP_DISTANCE:
                self.obstacle_count += 1
                if s.front < BACKUP_DISTANCE and s.rear > REAR_CLEAR_DISTANCE:
                    self.state = "BACKUP"
                    self.backup_start = now
                    self.log("TOO CLOSE ({:.2f} m) -> backing up".format(s.front))
                else:
                    self._start_avoid(now, s)
            else:
                if now >= self.segment_end:
                    self._new_segment(now)
                # don't turn into a nearby wall; cancel an ongoing turn too
                if self.segment_vz != 0.0 and self._turn_side_blocked(self.segment_vz, s):
                    self.log("{} vetoed: side too close".format(self.segment))
                    self.segment, self.segment_vz = "STRAIGHT", 0.0
                f = (s.front - STOP_DISTANCE) / (SLOW_DISTANCE - STOP_DISTANCE)
                f = max(0.0, min(1.0, f))
                speed = MIN_DRIVE_SPEED + (FORWARD_SPEED - MIN_DRIVE_SPEED) * f
                return speed, self.segment_vz

        if self.state == "BACKUP":
            if (now - self.backup_start > BACKUP_MAX_TIME
                    or s.front >= BACKUP_DONE_DISTANCE
                    or s.rear < REAR_STOP_DISTANCE):
                self._start_avoid(now, s)
            else:
                return -BACKUP_SPEED, 0.0

        # AVOID
        if s.front > CLEAR_DISTANCE:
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
                self.log("No way out, trying the other direction")
            else:
                self.log("Could not find a clear path")
                self.state = "DONE"
                self.done = True
                return 0.0, 0.0

        # brake to a stop before turning in place
        if abs(self.vx) > 0.01:
            return 0.0, 0.0
        return 0.0, self.avoid_dir * AVOID_TURN_RATE
