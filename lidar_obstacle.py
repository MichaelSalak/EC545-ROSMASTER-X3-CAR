#!/usr/bin/env python3
"""
Lidar reader for the ROSMASTER X3 (RPLIDAR A1) -- no ROS needed.

Talks to the RPLIDAR directly over USB serial (same approach as
random_drive.py, which talks to the motor board directly with
Rosmaster_Lib). Only needs pyserial, which Rosmaster_Lib already uses.

Run this file by itself to TEST / CALIBRATE the lidar.
The car's wheels never move in this mode:

    python3 lidar_obstacle.py
    python3 lidar_obstacle.py --port /dev/ttyUSB1 --front-offset 180
"""

import argparse
import glob
import math
import os
import threading
import time

try:
    import serial
except ImportError:          # lets sim_test.py run on a laptop without pyserial
    serial = None

# ---------------- Lidar configuration ----------------
# None = auto-detect: /dev/rplidar if it exists, otherwise the ttyUSB that
# is NOT the motor board (/dev/myserial). On our car that is /dev/ttyUSB1.
LIDAR_PORT = None
LIDAR_BAUD = 115200           # RPLIDAR A1 = 115200 (confirmed on the car)
MOTOR_BOARD_LINK = "/dev/myserial"
FALLBACK_PORT = "/dev/ttyUSB1"

# Raw lidar angle (degrees) that points at the FRONT of the car.
# Find it with calibration mode (see bottom of this file), then COMMIT the
# value so a `git pull` on the car doesn't lose it again.
FRONT_ANGLE_OFFSET = 0.0

# RPLIDAR reports angles clockwise. We convert so that
# +angle = LEFT of the car, -angle = RIGHT (same sign as the
# LEFT/RIGHT turn rates in random_drive.py). If the calibration shows
# left/right swapped, flip this.
LIDAR_CLOCKWISE = True

MIN_VALID_DIST = 0.12   # m, closer hits are the car's own parts -> ignored
MAX_VALID_DIST = 8.0    # m
DATA_TIMEOUT = 0.5      # s, no packets for this long -> lidar unhealthy
BIN_MAX_AGE = 0.4       # s, a reading is kept this long (~2 scans) unless
                        #    a newer VALID reading replaces it

# ---------------- Self-mask: landing-platform supports ----------------
# The platform's supports stand on the car, so the lidar sees them as
# obstacles a few cm away that never move. While the car is standing still
# before a run, the code LEARNS where they are and ignores them afterwards.
# Only readings no farther than the support (+ margin) are ignored in those
# few degrees; anything farther away in that direction is still seen.
SELF_MASK_MAX_DIST = 0.25     # m, only things this close can be part of the car
SELF_MASK_MIN_FRACTION = 0.7  # must be seen in 70% of checks while learning
SELF_MASK_MARGIN = 0.04       # m, ignore up to this far beyond the support
SELF_MASK_SPREAD = 2          # deg, also mask this many neighbouring degrees
SELF_MASK_MAX_WIDTH = 30      # deg, a wider close object is NOT a support
                              #      (e.g. a wall next to the car) -> not masked
# Optional fixed masks, used even without learning:
#   [(from_deg, to_deg, max_dist_m), ...]   e.g. [(40, 50, 0.22)]
# Calibration mode prints a ready-to-paste line for this.
SELF_MASK_FIXED = []

_STOP_CMD = b"\xA5\x25"
_SCAN_CMD = b"\xA5\x20"
_RESET_CMD = b"\xA5\x40"


def lidar_port_candidates():
    """Ports that might be the lidar, best guess first. Never the motor board.

    The motor board is /dev/myserial -> ttyUSB0 on our car; the lidar is the
    other ttyUSB (ttyUSB1). The numbers depend on plug-in order, so look it
    up. /dev/rplidar (Yahboom udev name) is tried last: on our car it exists
    but the lidar did not answer there.
    """
    motor = None
    if os.path.exists(MOTOR_BOARD_LINK):
        motor = os.path.realpath(MOTOR_BOARD_LINK)
    out = []
    for p in sorted(glob.glob("/dev/ttyUSB*")) + ["/dev/rplidar"]:
        if not os.path.exists(p):
            continue
        real = os.path.realpath(p)
        if real == motor or real in [os.path.realpath(q) for q in out]:
            continue
        out.append(p)
    return out or [FALLBACK_PORT]


def find_lidar_port():
    return lidar_port_candidates()[0]


class Lidar(object):
    """Reads RPLIDAR scans in a background thread.

    Keeps one reading per degree in the robot frame
    (0 = front, +90 = left, +-180 = back, -90 = right).
    """

    def __init__(self, port=None, baudrate=LIDAR_BAUD,
                 front_offset=FRONT_ANGLE_OFFSET, clockwise=LIDAR_CLOCKWISE):
        if port or LIDAR_PORT:
            self._candidates = [port or LIDAR_PORT]
        else:
            self._candidates = lidar_port_candidates()
        self.port = self._candidates[0]
        self.baudrate = baudrate
        self.front_offset = front_offset
        self.clockwise = clockwise

        self._dist = [float("inf")] * 360   # m
        self._angle = [0.0] * 360           # exact robot angle of the reading
        self._raw = [0.0] * 360             # raw angle that filled each bin
        self._stamp = [-1e9] * 360          # time of last VALID reading
        self._lock = threading.Lock()

        # readings in bin i closer than _mask[i] are the car's own parts
        self._mask = [0.0] * 360
        for a, b, d in SELF_MASK_FIXED:
            a, b = int(a), int(b)
            if b < a:                 # e.g. (175, -175) = across the back
                b += 360
            for deg in range(a, b + 1):
                self._mask[deg % 360] = max(self._mask[deg % 360], d)
        self.mask_max_dist = SELF_MASK_MAX_DIST   # main raises it for a big platform
        self._close_stamp = [-1e9] * 360    # last return within mask_max_dist
        self._close_dist = [0.0] * 360
        self._learn_hits = None
        self._learn_far = None
        self._learn_samples = 0

        self._ser = None
        self._thread = None
        self._running = False
        self.last_data_time = 0.0
        self.error = None

    # ---------- start / stop ----------
    def start(self):
        """Open the lidar. With auto-detect, tries each candidate port."""
        errors = []
        for port in self._candidates:
            self.port = port
            try:
                self._start_on_port()
                return
            except Exception as e:
                errors.append("{}: {}".format(port, e))
                if len(self._candidates) > 1:
                    print("  no lidar on {} ({})".format(port, e))
        raise RuntimeError(
            "Lidar not found. Tried:\n  " + "\n  ".join(errors) +
            "\nCheck `ls -l /dev/ttyUSB* /dev/myserial`, that the lidar spins,"
            " and reseat its USB cable.")

    def _start_on_port(self):
        if (os.path.exists(MOTOR_BOARD_LINK) and
                os.path.realpath(self.port) == os.path.realpath(MOTOR_BOARD_LINK)):
            raise RuntimeError(
                "{} is the MOTOR BOARD, not the lidar. "
                "Check `ls -l /dev/ttyUSB* /dev/myserial`.".format(self.port))
        self._ser = serial.Serial(self.port, self.baudrate, timeout=0.2)
        self._ser.setDTR(False)          # spins the motor on RPLIDAR A1
        time.sleep(0.5)
        if not self._request_scan():
            # second try: full reset of the lidar, then ask again
            self._ser.write(_RESET_CMD)
            time.sleep(1.0)
            if not self._request_scan():
                self.stop()
                raise RuntimeError(
                    "No scan reply from lidar on {} at {} baud. "
                    "Run `python3 lidar_probe.py` to diagnose.".format(
                        self.port, self.baudrate))

        self._running = True
        self._thread = threading.Thread(target=self._read_loop)
        self._thread.daemon = True
        self._thread.start()

        # wait (up to 3 s) for the first real data before returning
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if self.last_data_time > 0:
                return
            time.sleep(0.05)
        self.stop()
        raise RuntimeError("Lidar answered but sent no scan data")

    def _request_scan(self):
        """Stop any old scan, start a new one, wait up to 1.5 s for the reply.

        Leftover scan bytes can arrive before the reply, so search for the
        reply header instead of expecting it in the first 7 bytes.
        """
        self._ser.write(_STOP_CMD)       # clear any old scan
        time.sleep(0.2)
        self._ser.reset_input_buffer()
        self._ser.write(_SCAN_CMD)
        got = bytearray()
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            got.extend(self._ser.read(64))
            i = got.find(b"\xA5\x5A")
            if i >= 0 and len(got) >= i + 7:
                return True
        return False

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._ser is not None:
            try:
                self._ser.write(_STOP_CMD)
                time.sleep(0.01)
                self._ser.setDTR(True)   # stop motor (A1)
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    # ---------- background reading ----------
    def _read_loop(self):
        buf = bytearray()
        while self._running:
            try:
                waiting = self._ser.in_waiting
                buf.extend(self._ser.read(max(5, waiting)))
            except Exception as e:      # USB unplugged, etc.
                self.error = str(e)
                self._running = False
                break

            points, used = parse_packets(buf)
            del buf[:used]
            if points:
                self._store(points, time.monotonic())

    def _store(self, points, now):
        with self._lock:
            for raw_angle, dist_m in points:
                if not (0.0 < dist_m <= MAX_VALID_DIST):
                    continue                    # no echo / out of range
                angle = raw_angle - self.front_offset
                if self.clockwise:
                    angle = -angle
                angle = (angle + 180.0) % 360.0 - 180.0    # -180..180
                idx = int(round(angle)) % 360
                # every close return counts for learning the self-mask,
                # even ones below MIN_VALID_DIST (a support right at that
                # limit would otherwise be learned only half the time)
                if dist_m <= self.mask_max_dist:
                    self._close_stamp[idx] = now
                    self._close_dist[idx] = dist_m
                # Invalid returns (no echo, self-hit, out of range) are
                # SKIPPED. They used to overwrite the bin with "clear", so
                # dark/shiny/thin obstacles flickered away and the car drove
                # into them. The last valid reading now stays until it ages
                # out after BIN_MAX_AGE.
                if dist_m < MIN_VALID_DIST:
                    continue
                if dist_m <= self._mask[idx]:
                    continue                    # platform support, not an obstacle
                self._dist[idx] = dist_m
                self._angle[idx] = angle
                self._raw[idx] = raw_angle
                self._stamp[idx] = now
            self.last_data_time = now

    # ---------- queries used by the drive code ----------
    def is_healthy(self, now=None):
        """True if fresh lidar data is arriving."""
        if now is None:
            now = time.monotonic()
        return (self.error is None and
                now - self.last_data_time < DATA_TIMEOUT)

    def points(self, now=None):
        """Recent valid readings as [(robot_angle_deg, distance_m), ...]."""
        if now is None:
            now = time.monotonic()
        out = []
        with self._lock:
            for idx in range(360):
                if now - self._stamp[idx] <= BIN_MAX_AGE:
                    out.append((self._angle[idx], self._dist[idx]))
        return out

    def min_distance(self, from_deg, to_deg, now=None):
        """Closest obstacle between two robot-frame angles (deg).

        Example: min_distance(-30, 30) = closest thing in front.
        Returns (distance_m, angle_deg); distance is inf if clear.
        """
        if now is None:
            now = time.monotonic()
        best, best_angle = float("inf"), None
        with self._lock:
            for deg in range(int(from_deg), int(to_deg) + 1):
                idx = deg % 360
                if now - self._stamp[idx] <= BIN_MAX_AGE:
                    if self._dist[idx] < best:
                        best, best_angle = self._dist[idx], deg
        return best, best_angle

    # ---------- self-mask learning (car must stand still) ----------
    def begin_mask_learning(self):
        self._learn_hits = [0] * 360
        self._learn_far = [0.0] * 360
        self._learn_samples = 0

    def sample_mask(self, now=None):
        """Call every ~0.1 s while the car stands still."""
        if self._learn_hits is None:
            return
        if now is None:
            now = time.monotonic()
        if not self.is_healthy(now):
            return
        with self._lock:
            for idx in range(360):
                if now - self._close_stamp[idx] <= 0.25:
                    self._learn_hits[idx] += 1
                    if self._close_dist[idx] > self._learn_far[idx]:
                        self._learn_far[idx] = self._close_dist[idx]
        self._learn_samples += 1

    def finish_mask_learning(self):
        """Turn what was learned into the mask. Returns a list of text lines."""
        hits, far, n = self._learn_hits, self._learn_far, self._learn_samples
        self._learn_hits = None
        if hits is None or n < 5:
            return ["self-mask: not enough lidar data to learn (nothing masked)"]
        steady = [hits[i] >= SELF_MASK_MIN_FRACTION * n for i in range(360)]
        # widen by SELF_MASK_SPREAD so one support isn't split into pieces
        grown = [any(steady[(i + k) % 360]
                     for k in range(-SELF_MASK_SPREAD, SELF_MASK_SPREAD + 1))
                 for i in range(360)]
        if all(grown):
            return ["self-mask: something is close ALL around the car - "
                    "nothing masked. Check the lidar view!"]
        # group neighbouring degrees into clusters (wrapping at 180)
        start = grown.index(False)
        clusters, cur = [], []
        for k in range(1, 361):
            i = (start + k) % 360
            if grown[i]:
                cur.append(i)
            elif cur:
                clusters.append(cur)
                cur = []
        lines = []
        new_mask = list(self._mask)
        for c in clusters:
            lo, hi = _signed(c[0]), _signed(c[-1])
            reach = max(far[i] for i in c)
            width = len(c) - 2 * SELF_MASK_SPREAD
            if width > SELF_MASK_MAX_WIDTH:
                lines.append("self-mask: NOT masking {:+d}..{:+d} deg ({:.2f} m): "
                             "too wide to be a support - is the car next to "
                             "something?".format(lo, hi, reach))
                continue
            limit = max(reach + SELF_MASK_MARGIN, MIN_VALID_DIST)
            for i in c:
                new_mask[i] = max(new_mask[i], limit)
            lines.append("self-mask: ignoring {:+d}..{:+d} deg closer than "
                         "{:.2f} m (support)".format(lo, hi, limit))
        if not lines:
            lines.append("self-mask: no supports seen (nothing masked)")
        with self._lock:
            self._mask = new_mask
            for i in range(360):      # drop readings that are now masked
                if self._dist[i] <= self._mask[i]:
                    self._stamp[i] = -1e9
        return lines

    def mask_as_config(self):
        """The current mask as a SELF_MASK_FIXED line to paste into this file."""
        out, k = [], 0
        m = [self._mask[d % 360] for d in range(-180, 180)]   # m[k] = angle k-180
        while k < 360:
            if m[k] > 0:
                j = k
                while j + 1 < 360 and abs(m[j + 1] - m[k]) < 1e-9:
                    j += 1
                out.append("({}, {}, {:.2f})".format(k - 180, j - 180, m[k]))
                k = j + 1
            else:
                k += 1
        return "SELF_MASK_FIXED = [{}]".format(", ".join(out))

    def nearest_raw(self):
        """(distance_m, robot_angle, raw_lidar_angle) of nearest point."""
        dist, angle = self.min_distance(-180, 179)
        if angle is None:
            return dist, None, None
        return dist, angle, self._raw[angle % 360]


def _signed(idx):
    """Bin index 0..359 -> angle -180..179."""
    return idx - 360 if idx >= 180 else idx


def parse_packets(buf):
    """Decode RPLIDAR standard-scan packets (5 bytes each).

    Returns ([(raw_angle_deg, distance_m), ...], bytes_used).
    Skips bytes until packets line up (re-sync after noise).
    """
    points = []
    i = 0
    n = len(buf)
    while n - i >= 5:
        b0, b1 = buf[i], buf[i + 1]
        start_flag = b0 & 0x01
        inv_start_flag = (b0 >> 1) & 0x01
        check_bit = b1 & 0x01
        if start_flag == inv_start_flag or check_bit != 1:
            i += 1            # not aligned, slide one byte
            continue
        b2, b3, b4 = buf[i + 2], buf[i + 3], buf[i + 4]
        i += 5

        quality = b0 >> 2
        angle = ((b1 >> 1) | (b2 << 7)) / 64.0
        dist_mm = (b3 | (b4 << 8)) / 4.0
        if quality == 0 or dist_mm == 0:
            dist_m = float("inf")       # no return at this angle
        else:
            dist_m = dist_mm / 1000.0
        points.append((angle % 360.0, dist_m))
    return points, i


# ---------------- Calibration / test mode ----------------
def _fmt(d):
    return "  clear" if math.isinf(d) else "{:5.2f} m".format(d)


def main():
    parser = argparse.ArgumentParser(description="Lidar calibration (wheels never move)")
    parser.add_argument("--port", help="lidar serial port (default: auto)")
    parser.add_argument("--front-offset", type=float, default=FRONT_ANGLE_OFFSET,
                        help="raw angle that points at the car's front")
    parser.add_argument("--no-mask", action="store_true",
                        help="don't learn the platform-support mask")
    args = parser.parse_args()

    lidar = Lidar(port=args.port, front_offset=args.front_offset)
    print("Opening lidar on {} (front offset {:.1f} deg) ...".format(
        lidar.port, lidar.front_offset))
    lidar.start()
    print("Lidar running. Ctrl+C to quit. (Motors are NOT used.)")
    if not args.no_mask:
        print("Learning platform supports for 3 s - keep hands and objects away...")
        lidar.begin_mask_learning()
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            time.sleep(0.1)
            lidar.sample_mask()
        for line in lidar.finish_mask_learning():
            print("  " + line)
        print("  To make it permanent, paste into lidar_obstacle.py:")
        print("    " + lidar.mask_as_config())
        print("")
    print("Box straight ahead -> nearest should read robot ~0 deg.")
    print("  If not, set FRONT_ANGLE_OFFSET to the printed RAW angle.")
    print("Box on the LEFT -> ~+90 deg. If it reads -90, flip LIDAR_CLOCKWISE.\n")
    try:
        while True:
            time.sleep(0.5)
            if not lidar.is_healthy():
                print("!! NO FRESH LIDAR DATA  error={}".format(lidar.error))
                continue
            front = lidar.min_distance(-30, 30)[0]
            left = lidar.min_distance(30, 100)[0]
            right = lidar.min_distance(-100, -30)[0]
            dist, angle, raw = lidar.nearest_raw()
            if angle is None:
                nearest = "nearest: none"
            else:
                nearest = "nearest: {:.2f} m at robot {:+4d} deg (raw {:5.1f})".format(
                    dist, angle, raw)
            print("FRONT {} | LEFT {} | RIGHT {} | {}".format(
                _fmt(front), _fmt(left), _fmt(right), nearest))
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()
        print("\nLidar stopped")


if __name__ == "__main__":
    main()
