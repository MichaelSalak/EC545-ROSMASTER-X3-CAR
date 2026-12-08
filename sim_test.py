#!/usr/bin/env python3
"""
Laptop simulator: OLD lidar logic (commit c80a7ed) vs NEW (drive_logic.py).

4 x 4 m room with walls, 2 boxes, 4 thin chair legs and a dark bag that
often gives no lidar echo. The lidar is ray-cast like an RPLIDAR A1
(5.5 rev/s, 360 samples/rev, swept while the car moves, random dropouts).
The NEW run feeds the real lidar_obstacle.Lidar._store() and the real
drive_logic.DriveController, so this tests the code that runs on the car.

It's a model with guessed dropout rates and car size, not proof.

    python3 sim_test.py [--runs N] [--seconds S] [--packet-loss 0.05] [--legs] [--radius R]
"""

import argparse
import math
import random
import sys
import types

try:
    import serial  # noqa: F401
except ImportError:
    sys.modules["serial"] = types.ModuleType("serial")

import drive_logic
import lidar_obstacle
from drive_logic import DriveController

DT = 0.05
SCAN_HZ = 5.5
SAMPLES_PER_REV = 360
BASE_DROPOUT = 0.02
RANGE_NOISE = 0.01
MOTOR_TAU = 0.10              # s, wheel speed lag
# simulated platform supports (car frame, x forward / y left, radius), in the
# lidar's scan plane like the real 10 cm supports; --legs turns them on
LEGS = [(0.09, 0.10, 0.012), (0.09, -0.10, 0.012),
        (-0.09, 0.10, 0.012), (-0.09, -0.10, 0.012)]
ROOM = 4.0

# ---------------- world ----------------
SEGMENTS = []                 # (x1, y1, x2, y2, dropout)
CIRCLES = []                  # (cx, cy, r, dropout)


def _box(x1, y1, x2, y2, dropout=0.0):
    SEGMENTS.extend([(x1, y1, x2, y1, dropout), (x2, y1, x2, y2, dropout),
                     (x2, y2, x1, y2, dropout), (x1, y2, x1, y1, dropout)])


_box(0.0, 0.0, ROOM, ROOM)                       # walls
_box(0.9, 2.6, 1.4, 3.1)                         # box 1
_box(2.7, 0.8, 3.2, 1.2)                         # box 2
for _x in (2.5, 2.9):                            # chair legs (3 cm)
    for _y in (2.6, 3.0):
        CIRCLES.append((_x, _y, 0.015, 0.30))
CIRCLES.append((1.2, 1.2, 0.13, 0.70))           # dark bag


def cast(px, py, ang, extra_circles=()):
    """Distance to first hit along a ray, or inf if no echo."""
    dx, dy = math.cos(ang), math.sin(ang)
    best, best_drop = float("inf"), 0.0
    for x1, y1, x2, y2, drop in SEGMENTS:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        wx, wy = x1 - px, y1 - py
        t = (wx * ey - wy * ex) / den
        if t <= 0 or t >= best:
            continue
        u = (wx * dy - wy * dx) / den
        if 0.0 <= u <= 1.0:
            best, best_drop = t, drop
    for cx, cy, r, drop in list(CIRCLES) + list(extra_circles):
        fx, fy = cx - px, cy - py
        b = fx * dx + fy * dy
        if b <= 0:
            continue
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        if disc < 0:
            continue
        t = b - math.sqrt(disc)
        if 0 < t < best:
            best, best_drop = t, drop
    if random.random() < BASE_DROPOUT + best_drop:
        return float("inf")
    return best + random.gauss(0, RANGE_NOISE)


def _to_car(px, py, th, x, y):
    dx, dy = x - px, y - py
    c, s = math.cos(th), math.sin(th)
    return dx * c + dy * s, -dx * s + dy * c


def _clip_hits_rect(ax, ay, bx, by, hx, hy):
    """Does segment A-B (car frame) intersect the rect |x|<=hx, |y|<=hy?"""
    t0, t1 = 0.0, 1.0
    dx, dy = bx - ax, by - ay
    for p, q in ((-dx, ax + hx), (dx, hx - ax), (-dy, ay + hy), (dy, hy - ay)):
        if p == 0:
            if q < 0:
                return False
        else:
            r = q / p
            if p < 0:
                t0 = max(t0, r)
            else:
                t1 = min(t1, r)
            if t0 > t1:
                return False
    return True


def _pt_rect_dist(x, y, hx, hy):
    return math.hypot(max(abs(x) - hx, 0.0), max(abs(y) - hy, 0.0))


def _pt_seg_dist(px, py, ax, ay, bx, by):
    ex, ey = bx - ax, by - ay
    l2 = ex * ex + ey * ey
    t = max(0.0, min(1.0, ((px - ax) * ex + (py - ay) * ey) / l2))
    return math.hypot(ax + t * ex - px, ay + t * ey - py)


def gap(px, py, th):
    """Smallest gap between car body and any obstacle (<= 0 = collision)."""
    # car body as a rectangle centred on the lidar (front/rear assumed equal)
    hx = max(drive_logic.BODY_FRONT, drive_logic.BODY_REAR)
    hy = drive_logic.BODY_HALF_WIDTH
    corners = [(hx, hy), (hx, -hy), (-hx, hy), (-hx, -hy)]
    best = float("inf")
    for x1, y1, x2, y2, _ in SEGMENTS:
        ax, ay = _to_car(px, py, th, x1, y1)
        bx, by = _to_car(px, py, th, x2, y2)
        if _clip_hits_rect(ax, ay, bx, by, hx, hy):
            return 0.0
        d = min(_pt_rect_dist(ax, ay, hx, hy), _pt_rect_dist(bx, by, hx, hy),
                min(_pt_seg_dist(cx, cy, ax, ay, bx, by) for cx, cy in corners))
        best = min(best, d)
    for cx, cy, r, _ in CIRCLES:
        x, y = _to_car(px, py, th, cx, cy)
        best = min(best, _pt_rect_dist(x, y, hx, hy) - r)
    return max(best, 0.0)


# ---------------- OLD logic (faithful copy of commit c80a7ed) ----------------
class OldBins(object):
    """Old Lidar._store: invalid returns OVERWRITE the bin with inf."""

    def __init__(self):
        self.dist = [float("inf")] * 360
        self.stamp = [-1e9] * 360

    def store(self, robot_angle, dist, now):
        idx = int(round(robot_angle)) % 360
        if dist < 0.12 or dist > 8.0:
            dist = float("inf")
        self.dist[idx] = dist
        self.stamp[idx] = now

    def min_distance(self, a, b, now):
        best = float("inf")
        for deg in range(int(a), int(b) + 1):
            idx = deg % 360
            if now - self.stamp[idx] <= 0.5 and self.dist[idx] < best:
                best = self.dist[idx]
        return best


class OldController(object):
    DIRECTIONS = [("STRAIGHT", 0.0), ("STRAIGHT", 0.0), ("LEFT", 0.15), ("RIGHT", -0.15)]

    def __init__(self, rng):
        self.rng = rng
        self.bins = OldBins()
        self.state = "DRIVE"
        self.vz_seg = 0.0
        self.seg_end = None
        self.avoid_dir = 1
        self.avoid_start = 0.0
        self.done = False
        self.obstacle_count = 0

    def _seg(self, now):
        _, self.vz_seg = self.rng.choice(self.DIRECTIONS)
        self.seg_end = now + self.rng.uniform(2.0, 4.0)

    def step(self, now):
        if self.seg_end is None:
            self._seg(now)
        b = self.bins
        front = b.min_distance(-30, 30, now)
        left = b.min_distance(30, 100, now)
        right = b.min_distance(-100, -30, now)
        if self.state == "DRIVE" and front < 0.35:
            self.obstacle_count += 1
            self.avoid_dir = 1 if left >= right else -1
            self.state = "AVOID"
            self.avoid_start = now
        if self.state == "AVOID":
            if front > 0.50:
                self.state = "DRIVE"
                self._seg(now)
            elif now - self.avoid_start > 15.0:
                self.done = True
                return 0.0, 0.0
        if self.state == "AVOID":
            return 0.0, self.avoid_dir * 0.4
        if now >= self.seg_end:
            self._seg(now)
        speed = 0.08
        if front < 0.60:
            speed *= max(0.4, (front - 0.35) / (0.60 - 0.35))
        return speed, self.vz_seg


# ---------------- one run ----------------
def run(kind, seed, seconds, packet_loss, legs=False, radius=None):
    random.seed(seed * 7919 + 1)
    rng = random.Random(seed)
    # random clear start pose
    while True:
        px, py = rng.uniform(0.4, ROOM - 0.4), rng.uniform(0.4, ROOM - 0.4)
        th = rng.uniform(-math.pi, math.pi)
        if gap(px, py, th) > 0.35:
            break

    if kind == "old":
        ctrl = OldController(rng)
    else:
        ctrl = DriveController(rng=rng, log=lambda *a: None, home_radius=radius)
        lidar = lidar_obstacle.Lidar(port="sim", front_offset=0.0, clockwise=True)
    start_x, start_y = px, py
    max_home = 0.0
    mask_ok = True

    def leg_circles(px, py, th):
        if not legs:
            return ()
        c, s_ = math.cos(th), math.sin(th)
        return [(px + lx * c - ly * s_, py + lx * s_ + ly * c, r, 0.05)
                for lx, ly, r in LEGS]

    motor_cmd = (0.0, 0.0)      # what the motor board last received
    vel = [0.0, 0.0]            # actual wheel speeds
    last_sent = None
    prev_out = (0.0, 0.0)
    scan_angle = 0.0
    rays_per_tick = SCAN_HZ * SAMPLES_PER_REV * DT
    ray_acc = 0.0
    collisions = 0
    in_contact = False
    jumps = 0
    min_gap = float("inf")
    gave_up = False
    t = 0.0

    if kind == "new":
        # stand still for 2 s and learn the platform supports, like the car
        lidar.begin_mask_learning()
        scan_angle = 0.0
        while t < 2.0:
            ray_acc += rays_per_tick
            n = int(ray_acc)
            ray_acc -= n
            pts = []
            for _ in range(n):
                scan_angle = (scan_angle + 360.0 / SAMPLES_PER_REV) % 360.0
                pts.append((scan_angle, cast(px, py, th + math.radians(scan_angle),
                                             leg_circles(px, py, th))))
            lidar._store([((-a) % 360.0, d) for a, d in pts], t)
            lidar.sample_mask(t)
            t += DT
        lines = lidar.finish_mask_learning()
        if legs and not any("ignoring" in ln for ln in lines):
            mask_ok = False
        t0 = t
    else:
        t0 = 0.0
    seconds += t0

    while t < seconds:
        # --- lidar sweep during this tick ---
        ray_acc += rays_per_tick
        n = int(ray_acc)
        ray_acc -= n
        raw_points = []
        for _ in range(n):
            scan_angle = (scan_angle + 360.0 / SAMPLES_PER_REV) % 360.0
            d = cast(px, py, th + math.radians(scan_angle),
                     leg_circles(px, py, th) if kind == "new" else ())
            raw_points.append((scan_angle, d))
        if kind == "old":
            for ang, d in raw_points:
                ctrl.bins.store(ang, d, t)
            out = ctrl.step(t)
        else:
            # robot angle is CCW; the RPLIDAR reports clockwise raw angles
            lidar._store([((-a) % 360.0, d) for a, d in raw_points], t)
            out = ctrl.step(t, DT, lidar.points(t))
        if ctrl.done:
            gave_up = True
            break

        if abs(out[0] - prev_out[0]) > 0.035 or abs(out[1] - prev_out[1]) > 0.2:
            jumps += 1
        prev_out = out

        # --- motor link ---
        send = (kind == "new") or (out != last_sent)
        if send:
            last_sent = out
            if random.random() >= packet_loss:
                motor_cmd = out

        # --- physics ---
        a = DT / (MOTOR_TAU + DT)
        vel[0] += (motor_cmd[0] - vel[0]) * a
        vel[1] += (motor_cmd[1] - vel[1]) * a
        nth = th + vel[1] * DT
        nx = px + vel[0] * math.cos(th + vel[1] * DT / 2) * DT
        ny = py + vel[0] * math.sin(th + vel[1] * DT / 2) * DT
        g = gap(nx, ny, nth)
        if g <= 0.0:
            if not in_contact:
                collisions += 1
            in_contact = True
            vel = [0.0, 0.0]            # blocked: stay put
        else:
            in_contact = False
            px, py, th = nx, ny, nth
            min_gap = min(min_gap, g)
        max_home = max(max_home, math.hypot(px - start_x, py - start_y))
        t += DT

    return {"collisions": collisions, "jumps": jumps, "min_gap": min_gap,
            "gave_up": gave_up, "obstacles": ctrl.obstacle_count,
            "max_home": max_home, "mask_ok": mask_ok}


def summary(kind, results):
    n = len(results)
    coll = sum(r["collisions"] for r in results)
    runs_coll = sum(1 for r in results if r["collisions"])
    gave = sum(1 for r in results if r["gave_up"])
    jumps = sum(r["jumps"] for r in results) / float(n)
    gap_ = min(r["min_gap"] for r in results)
    obs = sum(r["obstacles"] for r in results) / float(n)
    far = max(r["max_home"] for r in results)
    bad_mask = sum(1 for r in results if not r["mask_ok"])
    print("{:4s} | collisions {:3d} (in {:2d} runs) | gave up {:2d} | "
          "jumps/run {:5.1f} | obstacles/run {:4.1f} | closest gap {:4.1f} cm | "
          "farthest from start {:.2f} m{}".format(
              kind.upper(), coll, runs_coll, gave, jumps, obs, gap_ * 100, far,
              " | MASK NOT LEARNED in {} runs".format(bad_mask) if bad_mask else ""))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--runs", type=int, default=20)
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--packet-loss", type=float, default=0.0,
                   help="fraction of motor commands lost on the serial link")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--legs", action="store_true",
                   help="add platform supports on the car (NEW logic only; OLD "
                        "would see them as obstacles all the time)")
    p.add_argument("--radius", type=float, default=None,
                   help="stay-near-start radius for NEW (default: drive_logic.HOME_RADIUS)")
    p.add_argument("--new-only", action="store_true")
    a = p.parse_args()
    print("{} runs x {:.0f} s, motor packet loss {:.0%}{}".format(
        a.runs, a.seconds, a.packet_loss, ", platform supports ON" if a.legs else ""))
    kinds = ("new",) if (a.new_only or a.legs) else ("old", "new")
    for kind in kinds:
        res = [run(kind, a.seed + i, a.seconds, a.packet_loss, a.legs, a.radius)
               for i in range(a.runs)]
        summary(kind, res)


if __name__ == "__main__":
    main()
