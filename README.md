# EC545-ROSMASTER-X3-CAR

Ground vehicle for the drone-landing project: the car drives semi-randomly,
avoids obstacles with its RPLIDAR A1, and stays near where it started so the
drone can find it. The car and the drone never talk to each other: start them
at the same time (countdown beeps or `--start-at`).

## Files
| File | What it does |
|---|---|
| `random_drive_lidar.py` | **Main program**: random drive + lidar obstacle avoidance |
| `drive_logic.py` | All driving decisions and **all tunable numbers** (no hardware) |
| `lidar_obstacle.py` | RPLIDAR reader (no ROS). Run alone = calibration mode, wheels never move |
| `lidar_probe.py` | Lidar check-up: which port, which baud, is it healthy |
| `sim_test.py` | Laptop simulator: `python3 sim_test.py [--legs] [--runs 30 --seconds 60]` |
| `test_fake_hardware.py` | Laptop end-to-end test of the main program with a fake lidar + motor board |
| `random_drive.py` | Original random drive, no sensing |

## Quick test plan (about 10 min)
1. `git pull`, then `ls /dev/ttyUSB*` shows ttyUSB0 **and** ttyUSB1.
2. `python3 lidar_obstacle.py`. It learns the platform supports for 3 s (hands away!), then prints
   readings. Check that it says `ignoring ... (support)` once per support, and that a box straight ahead
   reads `robot ~0 deg`.
3. Wheels in the air: `python3 random_drive_lidar.py --dry-run --no-delay --duration 20`.
   Wave a hand in front: `OBSTACLE ... -> turning ...`.
4. Real run on the floor: `python3 random_drive_lidar.py`.

## Program car
- plug HDMI in **before** powering on (the Jetson only detects a monitor at boot); set the monitor input to HDMI
- plug the keyboard **directly into the car** (the monitor's USB hub doesn't work). Ctrl+Alt+T opens a terminal
- Wi-Fi: `nmcli device wifi connect "BU Guest"`
- **never unplug the SanDisk flash drive** (it holds the system). USB ports: motor board, flash drive, keyboard, lidar
- **charge the battery** before testing (main switch OFF while charging, light green = full). A low battery
  caused USB dropouts: the lidar went silent and the system drive disappeared (`command not found`)

## Get src files onto car
```
cd ~/ec545-2026/EC545-ROSMASTER-X3-CAR
git pull
```
If `git pull` complains about local changes to a file: `cp <file> ~/<file>_backup` then
`git checkout -- <file>` and pull again. Put back any value you need (e.g. `FRONT_ANGLE_OFFSET`) and
upload it to GitHub so it isn't lost again.

## Lidar
- Port is auto-detected (it tries each ttyUSB, never the motor board `/dev/myserial`). Override: `--port /dev/ttyUSB0`.
  The numbers can swap between boots.
- Problems: `python3 lidar_probe.py` tells you which port answers and at which baud.
  0 bytes from the lidar port = cable/power problem (reseat the small cable between the lidar and its adapter board, charge the battery).
- Calibrate the direction: box straight ahead must read ~0 deg, box on the LEFT ~+90 deg.
  If not, set `FRONT_ANGLE_OFFSET` (to the printed raw angle) / flip `LIDAR_CLOCKWISE` in `lidar_obstacle.py`.

## Landing platform
- **Supports in the lidar's view:** before every run the car stands still and *learns* where the supports are
  (things closer than ~25 cm that never move), then ignores only those few degrees up to the support's
  distance. It prints e.g. `self-mask: ignoring +42..+54 deg closer than 0.18 m (support)`.
  Keep hands/objects away from the lidar during the countdown.
  `NOT masking ... too wide` = something big was next to the car at the start (move the car), or the supports
  are wider than 30 deg (raise `SELF_MASK_MAX_WIDTH` in `lidar_obstacle.py`).
  To fix the mask permanently, paste the `SELF_MASK_FIXED = [...]` line that calibration mode prints.
- **Bigger footprint:** if the platform sticks out past the car, measure from the **lidar centre** to the
  platform's front edge, rear edge and side edge, and either run with
  `--footprint FRONT REAR HALF_WIDTH` (e.g. `--footprint 0.20 0.20 0.17`) or set `BODY_FRONT`, `BODY_REAR`,
  `BODY_HALF_WIDTH` in `drive_logic.py`. All slow / stop / turn distances move with these automatically.
- The lidar only sees its own scan plane: obstacles must be taller than the lidar, and nothing at platform
  height that is *not* also at lidar height is seen.

## Run random_drive_lidar.py
```
python3 random_drive_lidar.py                       # 15 s countdown, drive 60 s
python3 random_drive_lidar.py --delay 10            # 10 s countdown
python3 random_drive_lidar.py --start-at 14:30:00   # start at that time on the car's clock (`date`)
python3 random_drive_lidar.py --duration 45         # drive 45 s
python3 random_drive_lidar.py --radius 1.0          # stay within ~1 m of the start (0 = no limit)
python3 random_drive_lidar.py --speed 0.08          # slower (default 0.16 m/s, max 0.30)
python3 random_drive_lidar.py --dry-run --no-delay  # lidar on, motors OFF
```
- type the command, unplug HDMI (**not** the lidar), press Enter, unplug the keyboard, put the car on the floor
- the car beeps 3-2-1, then a long **GO** beep when it starts driving. The drone team can launch on GO.
  The start time is counted from pressing Enter, so it doesn't depend on how long the lidar takes to start
- it drives for 60 s (drone takeoff to landing is ~30-45 s), brakes smoothly, and beeps once at the end
- it steers back when it gets more than 1.5 m from where it started (estimated from its own speeds, so
  roughly; in a cluttered room it can overshoot by ~0.3 m)
- it stops early only if the lidar fails for 3 s or it is boxed in for ~16 s
- each run writes `logs/drive_<time>.csv` and `logs/drive_<time>_info.txt` (settings, mask, why it stopped)

## Tuning (all in `drive_logic.py`)
Gaps are measured from the **edge of the car/platform** (`BODY_*`), not the lidar.
| Setting | Value | Meaning |
|---|---|---|
| `SLOW_GAP` | 0.65 m | start slowing down |
| `STOP_GAP` | 0.25 m | stop and turn away |
| `CLEAR_GAP` | 0.45 m | path clear again (must hold 0.25 s) |
| `EMERGENCY_GAP` | 0.13 m | cut speed instantly |
| `BACKUP_GAP` | 0.10 m | reverse before turning |
| `SIDE_CAUTION_GAP` | 0.27 m | don't turn toward a side closer than this |
| `TURN_CLEARANCE` | 0.05 m | room needed around the corners to turn in place, else back up first |
| `FORWARD_SPEED` | 0.16 m/s | cruise speed (`--speed`); the gentle turn rate scales with it |
| `HOME_RADIUS` | 1.5 m | stay near the start (`--radius`) |
| `MIN_DRIVE_SPEED` | 0.03 m/s | raise if the motors stutter at low speed |
| `LIN_ACCEL` / `LIN_DECEL` / `ANG_ACCEL` | 0.10 / 0.40 / 0.80 | smoothness |

After changing logic, run on a laptop: `python3 sim_test.py --legs` and `python3 test_fake_hardware.py`.

## Other car info
- whoami        --> jetson         (username), hostname rm2
- hostname -I   --> 10.193.102.38  (car ip address on BU Guest)
- ls /opt/ros   --> melodic        (ROS 1; this code doesn't use ROS)
- python version: 3.6.9
- lidar: RPLIDAR A1, 115200 baud
