# EC545-ROSMASTER-X3-CAR

## Files
| File | What it does |
|---|---|
| `random_drive.py` | Original random drive, no sensing |
| `random_drive_lidar.py` | **Main program**: random drive + lidar obstacle avoidance (20 Hz, smooth) |
| `drive_logic.py` | All driving decisions and **all tunable numbers** (no hardware, runs in the simulator) |
| `lidar_obstacle.py` | RPLIDAR reader (no ROS). Run alone = calibration mode, wheels never move |
| `sim_test.py` | Laptop simulator: old vs new logic. `python3 sim_test.py [--runs 40 --seconds 90 --packet-loss 0.05]` |

## Program car:
- plug HDMI in **before** powering on (the Jetson only detects a monitor at boot); set the monitor input to HDMI
- plug the keyboard **directly into the car** (the monitor's USB hub doesn't work). Ctrl+Alt+T opens a terminal
- Wi-Fi: `nmcli device wifi connect "BU Guest"`
- **never unplug the SanDisk flash drive.** The 4 USB ports are motor board, flash drive, keyboard, lidar (depth camera unplugged)

## Get src files onto car:
```
cd ~/ec545-2026/EC545-ROSMASTER-X3-CAR
git pull
```
If `git pull` complains about local changes: `git diff` (write down the values!), `git stash`, `git pull`, then put the values back and commit them.

## Check the lidar is connected
`ls /dev/ttyUSB*` must show **ttyUSB0 and ttyUSB1** (ttyUSB0 = motor board = `/dev/myserial`).
If only ttyUSB0 shows, reseat the lidar USB at both ends (the micro-USB on the lidar adapter board comes loose).
The lidar port is auto-detected (the ttyUSB that is not the motor board). Override with `--port /dev/ttyUSB1`.

## Calibrate (once, and again when the landing platform is mounted)
1. `python3 lidar_obstacle.py` (wheels never move)
2. Box straight ahead: "nearest" should be at robot ~0 deg. If not, set `FRONT_ANGLE_OFFSET` in `lidar_obstacle.py` to the printed **raw** angle (or test first with `--front-offset <raw>`).
3. Box on the LEFT should read ~+90 deg. If it reads -90, flip `LIDAR_CLOCKWISE`.
4. Measure the car's width and set `CAR_HALF_WIDTH` in `drive_logic.py`.
5. **Commit** the values so a later `git pull` doesn't lose them.

## Run random_drive_lidar.py
- test first with the wheels in the air: `python3 random_drive_lidar.py --no-delay --dry-run`
- get `python3 random_drive_lidar.py` typed out before pressing enter (options: `--duration 60`, `--no-delay`, `--port`)
- unplug mouse and monitor (**not** the lidar)
- press enter, quickly unplug keyboard, and put car on floor within 15 s
- the car stops on its own after 40 s (timer starts after the 15 s delay)
- each run writes `logs/drive_<time>.csv`. Check that `front_m` is steady near obstacles and `loop_ms` stays well under 50

## Tuning (all in `drive_logic.py`, distances measured from the lidar centre)
| Setting | Value | Meaning |
|---|---|---|
| `SLOW_DISTANCE` | 0.80 m | start slowing down |
| `STOP_DISTANCE` | 0.40 m | stop and turn away |
| `CLEAR_DISTANCE` | 0.60 m | path clear again (must hold 0.25 s) |
| `EMERGENCY_DISTANCE` | 0.28 m | cut speed instantly |
| `BACKUP_DISTANCE` | 0.25 m | reverse before turning |
| `MIN_DRIVE_SPEED` | 0.03 m/s | raise this if the motors stutter at low speed |
| `LIN_ACCEL` / `LIN_DECEL` / `ANG_ACCEL` | 0.10 / 0.40 / 0.80 | smoothness (braking faster than speeding up) |

Obstacles must be taller than the lidar's scan plane (about 20-25 cm off the floor).
After changing logic, run `python3 sim_test.py` and compare OLD vs NEW.

## Other car info from cmd:
- whoami        --> jetson         (username)
- hostname -I   --> 10.193.102.38  (car ip address)
- ls /opt/ros   --> melodic        (running ROS 1; this code doesn't use ROS)
- python version: 3.6.9
- lidar: RPLIDAR A1, 115200 baud, /dev/ttyUSB1
