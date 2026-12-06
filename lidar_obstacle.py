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

_STOP_CMD = b"\xA5\x25"
_SCAN_CMD = b"\xA5\x20"


def find_lidar_port():
    """Best guess for the lidar's serial port.

    The motor board is /dev/myserial -> ttyUSB0 on our car; the lidar is the
    other ttyUSB. The numbers depend on plug-in order, so look it up.
    """
    if os.path.exists("/dev/rplidar"):
        return "/dev/rplidar"
    motor = None
    if os.path.exists(MOTOR_BOARD_LINK):
        motor = os.path.realpath(MOTOR_BOARD_LINK)
    candidates = [p for p in sorted(glob.glob("/dev/ttyUSB*"))
                  if os.path.realpath(p) != motor]
    if candidates:
        return candidates[0]
    return FALLBACK_PORT


class Lidar(object):
    """Reads RPLIDAR scans in a background thread.

    Keeps one reading per degree in the robot frame
    (0 = front, +90 = left, +-180 = back, -90 = right).
    """

    def __init__(self, port=None, baudrate=LIDAR_BAUD,
                 front_offset=FRONT_ANGLE_OFFSET, clockwise=LIDAR_CLOCKWISE):
        self.port = port or LIDAR_PORT or find_lidar_port()
        self.baudrate = baudrate
        self.front_offset = front_offset
        self.clockwise = clockwise

        self._dist = [float("inf")] * 360   # m
        self._angle = [0.0] * 360           # exact robot angle of the reading
        self._raw = [0.0] * 360             # raw angle that filled each bin
        self._stamp = [-1e9] * 360          # time of last VALID reading
        self._lock = threading.Lock()

        self._ser = None
        self._thread = None
        self._running = False
        self.last_data_time = 0.0
        self.error = None

    # ---------- start / stop ----------
    def start(self):
        if (os.path.exists(MOTOR_BOARD_LINK) and
                os.path.realpath(self.port) == os.path.realpath(MOTOR_BOARD_LINK)):
            raise RuntimeError(
                "{} is the MOTOR BOARD, not the lidar. "
                "Check `ls -l /dev/ttyUSB* /dev/myserial`.".format(self.port))
        self._ser = serial.Serial(self.port, self.baudrate, timeout=0.2)
        self._ser.setDTR(False)          # spins the motor on RPLIDAR A1
        time.sleep(0.5)
        self._ser.write(_STOP_CMD)       # clear any old scan
        time.sleep(0.05)
        self._ser.reset_input_buffer()
        self._ser.write(_SCAN_CMD)

        descriptor = self._ser.read(7)
        if (len(descriptor) != 7 or descriptor[0] != 0xA5
                or descriptor[1] != 0x5A):
            self.stop()
            raise RuntimeError(
                "No scan reply from lidar on {} at {} baud. "
                "Check the port/baud rate and reseat the USB cable.".format(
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
                # Invalid returns (no echo, self-hit, out of range) are
                # SKIPPED. They used to overwrite the bin with "clear", so
                # dark/shiny/thin obstacles flickered away and the car drove
                # into them. The last valid reading now stays until it ages
                # out after BIN_MAX_AGE.
                if not (MIN_VALID_DIST <= dist_m <= MAX_VALID_DIST):
                    continue
                angle = raw_angle - self.front_offset
                if self.clockwise:
                    angle = -angle
                angle = (angle + 180.0) % 360.0 - 180.0    # -180..180
                idx = int(round(angle)) % 360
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

    def nearest_raw(self):
        """(distance_m, robot_angle, raw_lidar_angle) of nearest point."""
        dist, angle = self.min_distance(-180, 179)
        if angle is None:
            return dist, None, None
        return dist, angle, self._raw[angle % 360]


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
    args = parser.parse_args()

    lidar = Lidar(port=args.port, front_offset=args.front_offset)
    print("Opening lidar on {} (front offset {:.1f} deg) ...".format(
        lidar.port, lidar.front_offset))
    lidar.start()
    print("Lidar running. Ctrl+C to quit. (Motors are NOT used.)")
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
