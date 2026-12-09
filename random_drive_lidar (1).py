#!/usr/bin/env python3
"""
Random drive + lidar obstacle avoidance for the drone-landing demo.

Same semi-random path as random_drive.py (straight / left / right
segments of 2-4 s). The decisions live in drive_logic.py; this file only
does the hardware I/O:

  lidar -> DriveController.step() -> motors, at a fixed 20 Hz

  - while waiting to start, the car learns where the landing-platform
    supports are (the lidar sees them) and ignores them afterwards
  - countdown beeps (3-2-1-GO) so the drone team knows exactly when the
    car starts; or start at a set clock time with --start-at
  - the motor command is sent EVERY loop (a lost serial packet is fixed
    50 ms later instead of leaving the car at its old speed)
  - lidar stops sending data -> stop the car at once (fail-safe)
  - every loop is logged to logs/drive_<time>.csv (+ _info.txt)

The car and drone never talk to each other: just start both together.

Usage:
    python3 random_drive_lidar.py                    # 15 s delay, 60 s drive
    python3 random_drive_lidar.py --dry-run --no-delay   # lidar on, motors OFF
    python3 random_drive_lidar.py --delay 10 --duration 45
    python3 random_drive_lidar.py --start-at 14:30:00    # start at car clock time
    python3 random_drive_lidar.py --radius 1.0       # stay within ~1 m of start
    python3 random_drive_lidar.py --footprint 0.20 0.20 0.16   # platform size
"""

import argparse
import csv
import datetime
import math
import os
import sys
import time

from lidar_obstacle import Lidar
import drive_logic
from drive_logic import DriveController, Geometry

TEST_DURATION = 60.0       # s of driving (timer starts AFTER the delay).
                           # Drone takeoff -> landing is about 30-45 s.
START_DELAY = 15.0         # s to unplug + place car on floor
MIN_MASK_LEARN = 2.0       # s, the car stands still at least this long first
LOOP_PERIOD = 0.05         # s (20 Hz control loop)
LIDAR_FAULT_TIMEOUT = 3.0  # s, no lidar data this long -> end run
BEEP = True                # countdown beeps from the car's buzzer

HERE = os.path.dirname(os.path.abspath(__file__))


class DryRunBot(object):
    """Stands in for Rosmaster when testing without moving the car."""

    def set_car_motion(self, v_x, v_y, v_z):
        pass

    def set_beep(self, on_time):
        pass


def beep(bot, ms):
    if not BEEP:
        return
    try:
        bot.set_beep(int(ms))
    except Exception:
        pass            # no buzzer support: not worth stopping the run


def send_stop(bot, times=3):
    for _ in range(times):
        try:
            bot.set_car_motion(0.0, 0.0, 0.0)
        except Exception as e:
            print("stop command failed: {}".format(e))
        time.sleep(0.05)


def soft_stop(bot, vx, vz):
    """Normal end of a run: brake smoothly (a landed drone stays put), then stop."""
    while abs(vx) > 1e-6 or abs(vz) > 1e-6:
        vx = drive_logic._approach(vx, 0.0, 0.0, drive_logic.LIN_DECEL, LOOP_PERIOD)
        vz = drive_logic._approach(vz, 0.0, 0.0, drive_logic.ANG_ACCEL, LOOP_PERIOD)
        try:
            bot.set_car_motion(vx, 0.0, vz)
        except Exception:
            break
        time.sleep(LOOP_PERIOD)


def seconds_until(clock_text):
    """'14:30' or '14:30:15' (car's local clock) -> seconds from now."""
    parts = [int(p) for p in clock_text.split(":")]
    if len(parts) == 2:
        parts.append(0)
    if len(parts) != 3:
        raise ValueError("use HH:MM or HH:MM:SS")
    now = datetime.datetime.now()
    target = now.replace(hour=parts[0], minute=parts[1], second=parts[2],
                         microsecond=0)
    return (target - now).total_seconds()


def wait_and_learn(lidar, bot, go_time, learn):
    """Stand still until go_time (monotonic): learn the self-mask, count down, beep."""
    if learn:
        lidar.begin_mask_learning()
    end = go_time
    if end - time.monotonic() < MIN_MASK_LEARN - 0.1:
        print("(lidar start was slow: starting {:.1f} s late)".format(
            MIN_MASK_LEARN - (end - time.monotonic())))
        end = time.monotonic() + MIN_MASK_LEARN
    next_print = None
    beeped = set()
    while True:
        left = end - time.monotonic()
        if left <= 0:
            break
        if learn:
            lidar.sample_mask()
        whole = int(left + 0.999)
        if next_print is None or (whole != next_print and
                                  (whole <= 5 or whole % 5 == 0)):
            print("  starting in {} s".format(whole))
            next_print = whole
        if whole <= 3 and whole not in beeped:
            beeped.add(whole)
            beep(bot, 100)
        time.sleep(0.1)
    if learn:
        lines = lidar.finish_mask_learning()
        for line in lines:
            print(line)
        return lines
    return []


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dry-run", action="store_true",
                        help="read lidar and print decisions, motors off")
    parser.add_argument("--no-delay", action="store_true",
                        help="only a {:.0f} s wait (to learn the platform) "
                             "instead of the start delay".format(MIN_MASK_LEARN))
    parser.add_argument("--delay", type=float, default=START_DELAY,
                        help="seconds before driving (default %(default)s)")
    parser.add_argument("--start-at", metavar="HH:MM[:SS]",
                        help="start driving at this time on the car's clock")
    parser.add_argument("--duration", type=float, default=TEST_DURATION,
                        help="seconds of driving (default %(default)s)")
    parser.add_argument("--speed", type=float, default=drive_logic.FORWARD_SPEED,
                        help="cruise speed in m/s (default %(default)s; the "
                             "original was 0.08)")
    parser.add_argument("--radius", type=float, default=drive_logic.HOME_RADIUS,
                        help="steer back when this far (m) from the start; "
                             "0 = off (default %(default)s)")
    parser.add_argument("--footprint", type=float, nargs=3,
                        metavar=("FRONT", "REAR", "HALF_WIDTH"),
                        help="car+platform edges from the lidar centre in m "
                             "(default {} {} {})".format(drive_logic.BODY_FRONT,
                                                         drive_logic.BODY_REAR,
                                                         drive_logic.BODY_HALF_WIDTH))
    parser.add_argument("--no-mask", action="store_true",
                        help="don't learn/ignore the platform supports")
    parser.add_argument("--port", help="lidar serial port (default: auto)")
    args = parser.parse_args()

    # ----- check the arguments BEFORE touching any hardware -----
    if args.duration <= 0:
        sys.exit("--duration must be > 0")
    if not (drive_logic.MIN_DRIVE_SPEED <= args.speed <= 0.30):
        sys.exit("--speed must be between {} and 0.30 m/s".format(
            drive_logic.MIN_DRIVE_SPEED))
    if args.start_at:
        try:
            wait_s = seconds_until(args.start_at)
        except ValueError as e:
            sys.exit("bad --start-at {!r}: {}".format(args.start_at, e))
        print("Car clock is {}. Start at {} = in {:.0f} s.".format(
            datetime.datetime.now().strftime("%H:%M:%S"), args.start_at, wait_s))
        if wait_s < MIN_MASK_LEARN + 3:
            sys.exit("That time is in the past or too soon. "
                     "Is the car's clock right? (`date`)")
        if wait_s > 30 * 60:
            sys.exit("That is more than 30 min away. Is the car's clock right? (`date`)")
    elif args.no_delay:
        wait_s = 0.0            # just the learning time, counted once the lidar runs
    else:
        wait_s = max(args.delay, MIN_MASK_LEARN)
    # the start moment is fixed NOW (when Enter is pressed), so lidar
    # start-up time doesn't shift it
    go_time = time.monotonic() + wait_s
    geo = Geometry(*args.footprint) if args.footprint else Geometry()
    print(geo.describe())
    print("Drive {:.0f} s at {:.2f} m/s; stay within {}".format(
        args.duration, args.speed, "{:.1f} m of start".format(args.radius) if args.radius > 0
        else "(no limit)"))

    if args.dry_run:
        bot = DryRunBot()
        print("DRY RUN: motors will not move")
    else:
        from Rosmaster_Lib import Rosmaster
        bot = Rosmaster()
        send_stop(bot, 1)          # make sure nothing moves from a previous run

    lidar = Lidar(port=args.port)
    # supports stand on the car/platform, so they are no farther than its
    # farthest corner: make sure the self-mask looks that far
    corner = math.hypot(max(geo.front, geo.rear), geo.half_width)
    lidar.mask_max_dist = max(lidar.mask_max_dist, corner + 0.03)
    ctrl = DriveController(geometry=geo, home_radius=args.radius, speed=args.speed)

    log_dir = os.path.join(HERE, "logs")
    if not os.path.isdir(log_dir):
        os.makedirs(log_dir)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_name = os.path.join(log_dir, "drive_{}.csv".format(stamp))
    info_name = os.path.join(log_dir, "drive_{}_info.txt".format(stamp))
    log_file = open(log_name, "w")
    log = csv.writer(log_file)
    log.writerow(["t", "state", "segment", "front_m", "rear_m", "left_m",
                  "right_m", "nearest_m", "cmd_vx", "cmd_vz", "est_x", "est_y",
                  "home_dist", "loop_ms"])
    info = ["args: {}".format(" ".join(sys.argv[1:])), geo.describe(),
            "radius {} duration {} speed {}".format(args.radius, args.duration,
                                                    args.speed)]

    end_reason = "unknown"
    vx = vz = 0.0
    try:
        print("Opening lidar on {}".format(lidar.port))
        lidar.start()
        print("Lidar started on {}".format(lidar.port))
        info.append("lidar port {}".format(lidar.port))
        if args.no_delay:
            go_time = time.monotonic() + MIN_MASK_LEARN

        print("Waiting {:.0f} s - learning the platform supports, "
              "keep hands away from the lidar".format(go_time - time.monotonic()))
        info.extend(wait_and_learn(lidar, bot, go_time, not args.no_mask))
        beep(bot, 400)
        print("GO  ({})".format(datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]))

        start_time = time.monotonic()
        next_tick = start_time
        last_tick = start_time
        fault_start = None
        rows = 0

        while True:
            now = time.monotonic()
            if now - start_time >= args.duration:
                end_reason = "time is up"
                break
            dt = min(now - last_tick, 0.2)
            last_tick = now

            if not lidar.is_healthy(now):
                # FAIL-SAFE: never drive blind
                if fault_start is None:
                    fault_start = now
                    print("LIDAR FAULT - stopping car (error={})".format(lidar.error))
                if now - fault_start > LIDAR_FAULT_TIMEOUT:
                    end_reason = "lidar did not recover"
                    break
                vx, vz = ctrl.fault_stop()
                state_name = "LIDAR_FAULT"
            else:
                if fault_start is not None:
                    print("Lidar recovered")
                    fault_start = None
                vx, vz = ctrl.step(now, dt, lidar.points(now))
                state_name = ctrl.state
                if ctrl.done:
                    end_reason = "boxed in, no way out"
                    break

            # send EVERY loop, not only on change
            try:
                bot.set_car_motion(vx, 0.0, vz)
            except Exception as e:
                print("motor command failed: {}".format(e))

            s = ctrl.sensed
            work_ms = (time.monotonic() - now) * 1000.0
            log.writerow(["{:.3f}".format(now - start_time), state_name,
                          ctrl.segment, "{:.3f}".format(s.front),
                          "{:.3f}".format(s.rear), "{:.3f}".format(s.left),
                          "{:.3f}".format(s.right), "{:.3f}".format(s.nearest),
                          "{:.3f}".format(vx), "{:.3f}".format(vz),
                          "{:.2f}".format(ctrl.x), "{:.2f}".format(ctrl.y),
                          "{:.2f}".format(ctrl.home_distance()),
                          "{:.1f}".format(work_ms)])
            rows += 1
            if rows % 20 == 0:
                log_file.flush()       # keep the data if the power is cut

            # fixed-rate scheduling: sleep only for what's left of the period
            next_tick += LOOP_PERIOD
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()   # running late, don't try to catch up

    except KeyboardInterrupt:
        end_reason = "interrupted by user"
    except Exception as e:
        end_reason = "ERROR: {}".format(e)
        raise                                   # still stops the car (finally)

    finally:
        print("Stopping robot ({})".format(end_reason))
        if end_reason == "time is up":
            soft_stop(bot, vx, vz)
        send_stop(bot)
        beep(bot, 200)
        lidar.stop()
        log_file.close()
        info.append("end: {}".format(end_reason))
        info.append("obstacles avoided: {}".format(ctrl.obstacle_count))
        try:
            with open(info_name, "w") as f:
                f.write("\n".join(info) + "\n")
        except Exception:
            pass
        print("Obstacles avoided: {}".format(ctrl.obstacle_count))
        print("Log saved to {}".format(log_name))


if __name__ == "__main__":
    main()
