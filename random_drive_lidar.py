#!/usr/bin/env python3
"""
random_drive.py + lidar obstacle avoidance (smooth version).

Same semi-random path as random_drive.py (straight / left / right
segments of 2-4 s). The decisions live in drive_logic.py; this file only
does the hardware I/O:

  lidar -> DriveController.step() -> motors, at a fixed 20 Hz

  - the motor command is sent EVERY loop (a lost serial packet is fixed
    50 ms later instead of leaving the car at its old speed)
  - lidar stops sending data -> stop the car at once (fail-safe)
  - every loop is logged to logs/drive_<time>.csv

Usage:
    python3 random_drive_lidar.py                 # normal run
    python3 random_drive_lidar.py --dry-run       # lidar on, motors OFF
    python3 random_drive_lidar.py --no-delay --duration 60
"""

import argparse
import csv
import os
import time

from lidar_obstacle import Lidar
from drive_logic import DriveController

TEST_DURATION = 40.0       # seconds of driving (timer starts AFTER the delay)
START_DELAY = 15.0         # seconds to unplug + place car on floor
LOOP_PERIOD = 0.05         # s (20 Hz control loop)
LIDAR_FAULT_TIMEOUT = 3.0  # s, no lidar data this long -> end run


class DryRunBot(object):
    """Stands in for Rosmaster when testing without moving the car."""

    def set_car_motion(self, v_x, v_y, v_z):
        pass


def send_stop(bot, times=3):
    for _ in range(times):
        try:
            bot.set_car_motion(0.0, 0.0, 0.0)
        except Exception as e:
            print("stop command failed: {}".format(e))
        time.sleep(0.05)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dry-run", action="store_true",
                        help="read lidar and print decisions, motors off")
    parser.add_argument("--no-delay", action="store_true",
                        help="skip the 15 s start delay")
    parser.add_argument("--duration", type=float, default=TEST_DURATION,
                        help="seconds of driving (default %(default)s)")
    parser.add_argument("--port", help="lidar serial port (default: auto)")
    args = parser.parse_args()

    if args.dry_run:
        bot = DryRunBot()
        print("DRY RUN: motors will not move")
    else:
        from Rosmaster_Lib import Rosmaster
        bot = Rosmaster()

    lidar = Lidar(port=args.port)
    ctrl = DriveController()

    if not os.path.isdir("logs"):
        os.makedirs("logs")
    log_name = time.strftime("logs/drive_%Y%m%d_%H%M%S.csv")
    log_file = open(log_name, "w")
    log = csv.writer(log_file)
    log.writerow(["t", "state", "segment", "front_m", "rear_m", "left_m",
                  "right_m", "cmd_vx", "cmd_vz", "loop_ms"])

    try:
        print("Opening lidar on {}".format(lidar.port))
        lidar.start()
        print("Lidar started")

        if not args.no_delay:
            print("Starting random drive in {:.0f} seconds...".format(START_DELAY))
            time.sleep(START_DELAY)

        start_time = time.monotonic()
        next_tick = start_time
        last_tick = start_time
        fault_start = None

        while True:
            now = time.monotonic()
            if now - start_time >= args.duration:
                print("Time is up")
                break
            dt = min(now - last_tick, 0.2)
            last_tick = now

            if not lidar.is_healthy(now):
                # FAIL-SAFE: never drive blind
                if fault_start is None:
                    fault_start = now
                    print("LIDAR FAULT - stopping car (error={})".format(lidar.error))
                if now - fault_start > LIDAR_FAULT_TIMEOUT:
                    print("Lidar did not recover - ending run")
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
                    print("Ending run")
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
                          "{:.3f}".format(s.right), "{:.3f}".format(vx),
                          "{:.3f}".format(vz), "{:.1f}".format(work_ms)])

            # fixed-rate scheduling: sleep only for what's left of the period
            next_tick += LOOP_PERIOD
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()   # running late, don't try to catch up

    except KeyboardInterrupt:
        print("Interrupted by user")

    finally:
        print("Stopping robot")
        send_stop(bot)
        lidar.stop()
        log_file.close()
        print("Obstacles avoided: {}".format(ctrl.obstacle_count))
        print("Log saved to {}".format(log_name))


if __name__ == "__main__":
    main()
