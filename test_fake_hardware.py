#!/usr/bin/env python3
"""
End-to-end test of random_drive_lidar.py on a laptop, with FAKE hardware:
a fake RPLIDAR A1 (speaks the real serial protocol: a room 1 m away plus
4 platform supports) and a fake Rosmaster motor board that records every
command. Nothing here talks to the real car.

    python3 test_fake_hardware.py          # ~1 min, prints PASS/FAIL per test
"""

import datetime
import math
import sys
import threading
import time
import types

# ---------------- fake RPLIDAR ----------------
SUPPORTS = [48, 132, -48, -132]   # robot-frame angles of the fake supports


class FakeLidarSerial(object):
    behaviour = "normal"          # "normal" | "silent" | "unplug_after"
    unplug_after = 0.0

    def __init__(self, port, baudrate, timeout=0.2):
        self.port = port
        self.timeout = timeout
        self.buf = bytearray()
        self.scanning = False
        self.t_scan = 0.0
        self.sent_points = 0
        self.opened = time.monotonic()

    @staticmethod
    def _pkt(raw_angle, dist_mm, start):
        q = 15
        b0 = (q << 2) | (1 if start else 2)
        a = int(raw_angle * 64) & 0x7FFF
        b1 = ((a & 0x7F) << 1) | 1
        b2 = a >> 7
        d = int(dist_mm * 4)
        return bytes([b0, b1, b2, d & 0xFF, (d >> 8) & 0xFF])

    @staticmethod
    def _distance(robot_angle):
        for s in SUPPORTS:
            if abs(((robot_angle - s) + 180) % 360 - 180) <= 4:
                return 135.0                       # support at 13.5 cm
        return 1000.0                              # walls 1 m away

    def _produce(self):
        if not self.scanning:
            return
        due = int((time.monotonic() - self.t_scan) * 5.5 * 360)
        while self.sent_points < due and len(self.buf) < 20000:
            k = self.sent_points
            raw = (k * 1.0) % 360.0
            robot = (-raw + 180.0) % 360.0 - 180.0  # clockwise, offset 0
            self.buf += self._pkt(raw, self._distance(robot), k % 360 == 0)
            self.sent_points += 1

    def _check_unplug(self):
        if (self.behaviour == "unplug_after" and
                time.monotonic() - self.opened > self.unplug_after):
            raise IOError("device disconnected (fake)")

    @property
    def in_waiting(self):
        self._check_unplug()
        self._produce()
        return len(self.buf)

    def read(self, n=1):
        self._check_unplug()
        end = time.monotonic() + self.timeout
        while True:
            self._produce()
            if self.buf or time.monotonic() >= end:
                break
            time.sleep(0.005)
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def write(self, data):
        if self.behaviour == "silent":
            return len(data)
        if data == b"\xA5\x20":
            self.buf += b"\x3e\x81\x12"            # some junk first
            self.buf += b"\xA5\x5A\x05\x00\x00\x40\x81"
            self.scanning = True
            self.t_scan = time.monotonic()
            self.sent_points = 0
        elif data == b"\xA5\x25":
            self.scanning = False
        elif data == b"\xA5\x50":                # GET_INFO: model A1, fw 1.29
            self.buf += b"\xA5\x5A\x14\x00\x00\x00\x04"
            self.buf += bytes([0x18, 29, 1, 7]) + bytes(16)
        elif data == b"\xA5\x52":                # GET_HEALTH: OK
            self.buf += b"\xA5\x5A\x03\x00\x00\x00\x06" + bytes([0, 0, 0])
        return len(data)

    def setDTR(self, v):
        pass

    def reset_input_buffer(self):
        self.buf = bytearray()

    def close(self):
        pass


fake_serial = types.ModuleType("serial")
fake_serial.Serial = FakeLidarSerial
sys.modules["serial"] = fake_serial


# ---------------- fake motor board ----------------
class FakeRosmaster(object):
    last = None

    def __init__(self, *a, **k):
        self.motion = []        # (time, vx, vy, vz)
        self.beeps = []         # (time, ms)
        FakeRosmaster.last = self

    def set_car_motion(self, vx, vy, vz):
        self.motion.append((time.monotonic(), vx, vy, vz))

    def set_beep(self, on_time):
        self.beeps.append((time.monotonic(), on_time))


fake_rm = types.ModuleType("Rosmaster_Lib")
fake_rm.Rosmaster = FakeRosmaster
sys.modules["Rosmaster_Lib"] = fake_rm

import lidar_obstacle                                   # noqa: E402
lidar_obstacle.LIDAR_PORT = "/dev/fake_lidar"           # skip port search
import random_drive_lidar                               # noqa: E402

RESULTS = []


def run_main(args):
    sys.argv = ["random_drive_lidar.py"] + args
    t0 = time.monotonic()
    err = None
    try:
        random_drive_lidar.main()
    except SystemExit as e:
        err = "exit: {}".format(e)
    except Exception as e:
        err = "exception: {}".format(e)
    return t0, err


def check(name, cond, detail=""):
    RESULTS.append((name, cond))
    print("{} {}{}".format("PASS" if cond else "FAIL", name,
                           "  ({})".format(detail) if detail else ""))


def go_time(bot):
    long_beeps = [t for t, ms in bot.beeps if ms >= 400]
    return long_beeps[0] if long_beeps else None


def ends_with_stops(bot):
    tail = bot.motion[-3:]
    return len(tail) == 3 and all(m[1:] == (0.0, 0.0, 0.0) for m in tail)


def main():
    FakeLidarSerial.behaviour = "normal"

    print("\n=== 1. normal short run (--no-delay --duration 4) ===")
    t0, err = run_main(["--no-delay", "--duration", "4"])
    bot = FakeRosmaster.last
    check("no error", err is None, err)
    g = go_time(bot)
    check("GO beep after ~2 s of learning", g is not None and 1.9 < g - t0 < 4.5,
          "go after {:.2f} s".format(g - t0) if g else "no GO beep")
    drive = [m for m in bot.motion if g and g < m[0] <= g + 4.0]
    rate = len(drive) / 4.0
    check("motor command sent every loop (~20 Hz)", 17 <= rate <= 21,
          "{:.1f} Hz".format(rate))
    check("car reaches cruise speed 0.16 m/s (supports were masked)",
          max(m[1] for m in drive) > 0.155,
          "max vx {:.3f}".format(max(m[1] for m in drive)))
    check("never reverses/strafes in open room",
          min(m[1] for m in drive) >= 0 and all(m[2] == 0 for m in drive))
    jumps = sum(1 for a, b in zip(drive, drive[1:]) if abs(b[1] - a[1]) > 0.035)
    after_go = [m for m in bot.motion if g and m[0] > g]
    jumps = sum(1 for a, b in zip(after_go, after_go[1:]) if abs(b[1] - a[1]) > 0.035)
    check("smooth: no speed jumps, incl. the end-of-run stop", jumps == 0,
          "{} jumps".format(jumps))
    check("ends with 3 stop commands", ends_with_stops(bot))
    check("countdown beeps 2,1 + GO + end", len(bot.beeps) >= 4,
          str([ms for _, ms in bot.beeps]))

    print("\n=== 2. start delay is counted from pressing Enter (--delay 5) ===")
    t0, err = run_main(["--delay", "5", "--duration", "1"])
    g = go_time(FakeRosmaster.last)
    check("GO at 5 s (+-0.3)", g is not None and abs(g - t0 - 5.0) < 0.3,
          "{:.2f} s".format(g - t0) if g else "no GO")

    print("\n=== 3. --start-at a clock time ===")
    target = datetime.datetime.now() + datetime.timedelta(seconds=7)
    target = target.replace(microsecond=0)
    t0, err = run_main(["--start-at", target.strftime("%H:%M:%S"), "--duration", "1"])
    g = go_time(FakeRosmaster.last)
    if g is not None:
        go_wall = datetime.datetime.now() - datetime.timedelta(
            seconds=time.monotonic() - g)
        off = (go_wall - target).total_seconds()
    else:
        off = 99
    check("GO within 0.3 s of the set time", abs(off) < 0.3, "{:+.2f} s".format(off))

    print("\n=== 4. bad --start-at values exit BEFORE touching hardware ===")
    FakeRosmaster.last = None
    past = (datetime.datetime.now() - datetime.timedelta(minutes=5)).strftime("%H:%M")
    _, err = run_main(["--start-at", past])
    check("time in the past refused", err and err.startswith("exit") and
          FakeRosmaster.last is None, err)
    _, err = run_main(["--start-at", "banana"])
    check("garbage refused", err and err.startswith("exit") and
          FakeRosmaster.last is None, err)

    print("\n=== 5. lidar unplugged mid-run -> stop at once, end after 3 s ===")
    FakeLidarSerial.behaviour = "unplug_after"
    FakeLidarSerial.unplug_after = 4.5          # ~2.5 s into driving
    t0, err = run_main(["--no-delay", "--duration", "30"])
    bot = FakeRosmaster.last
    g = go_time(bot)
    fault_t = t0 + 4.5
    after = [m for m in bot.motion if m[0] > fault_t + 0.6]
    check("all commands are STOP shortly after the unplug",
          after and all(m[1] == 0 and m[3] == 0 for m in after),
          "{} commands after fault".format(len(after)))
    total = bot.motion[-1][0] - t0
    check("run ends ~3 s after the fault (not 30 s)", total < 10,
          "ended after {:.1f} s".format(total))
    check("ends with 3 stop commands", ends_with_stops(bot))

    print("\n=== 6. lidar silent (no reply) -> clear error, car never moves ===")
    FakeLidarSerial.behaviour = "silent"
    _, err = run_main(["--no-delay", "--duration", "5"])
    bot = FakeRosmaster.last
    check("error reported", err is not None and "Lidar not found" in err, err)
    check("car never commanded to move",
          all(m[1:] == (0.0, 0.0, 0.0) for m in bot.motion))

    print("\n=== 7. dry run never imports the motor board ===")
    FakeLidarSerial.behaviour = "normal"
    FakeRosmaster.last = None
    _, err = run_main(["--dry-run", "--no-delay", "--duration", "1"])
    check("dry run OK, no Rosmaster created", err is None and FakeRosmaster.last is None, err)

    print("\n=== 8. --footprint and --radius options ===")
    _, err = run_main(["--no-delay", "--duration", "1",
                       "--footprint", "0.2", "0.2", "0.17", "--radius", "1.0"])
    check("runs with a bigger platform footprint", err is None, err)
    t0, err = run_main(["--no-delay", "--duration", "3", "--speed", "0.08"])
    bot = FakeRosmaster.last
    check("--speed 0.08 caps the speed at 0.08",
          err is None and max(m[1] for m in bot.motion) <= 0.0801,
          "max vx {:.3f}".format(max(m[1] for m in bot.motion)))
    FakeRosmaster.last = None
    _, err = run_main(["--speed", "0.5"])
    check("too-fast --speed refused before touching hardware",
          err and err.startswith("exit") and FakeRosmaster.last is None, err)

    print("\n=== 9. lidar_probe.py finds the lidar ===")
    import io
    import contextlib
    import lidar_probe
    lidar_probe.glob.glob = lambda pat: ["/dev/ttyUSB0"] if "ttyUSB" in pat else []
    out = io.StringIO()
    sys.argv = ["lidar_probe.py"]
    with contextlib.redirect_stdout(out):
        lidar_probe.main()
    text = out.getvalue()
    print(text)
    check("probe reports RPLIDAR A1 healthy",
          "LIDAR FOUND: RPLIDAR A1" in text and "health: OK" in text)

    print("\n=== 10. calibration mode (lidar_obstacle.py) learns + prints ===")
    import _thread
    out = io.StringIO()
    sys.argv = ["lidar_obstacle.py"]
    threading.Timer(5.5, _thread.interrupt_main).start()
    with contextlib.redirect_stdout(out):
        lidar_obstacle.main()
    text = out.getvalue()
    print(text)
    check("calibration learns 4 supports",
          text.count("(support)") == 4, "{} found".format(text.count("(support)")))
    check("calibration prints readings with walls at 1 m",
          "FRONT  1.00 m" in text)
    check("calibration prints a SELF_MASK_FIXED line", "SELF_MASK_FIXED = [(" in text)

    bad = [n for n, ok in RESULTS if not ok]
    print("\n{} / {} checks passed".format(len(RESULTS) - len(bad), len(RESULTS)))
    if bad:
        print("FAILED: " + ", ".join(bad))
        sys.exit(1)


if __name__ == "__main__":
    main()
