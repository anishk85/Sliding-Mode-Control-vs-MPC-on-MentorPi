# Sliding Mode Control on the Hiwonder MentorPi

Trajectory tracking and navigation on a real Hiwonder MentorPi (Raspberry Pi 5, mecanum chassis driven as
a differential drive, MS200 lidar, IMU) with ROS 2 Humble. The project covers:

- **Localization**: Cartographer 2D (lidar + IMU) on a saved map, click-to-localize from RViz
- **System identification** and a fitted closed-loop model (delay, lag, gain, skid)
- **Controllers**: kinematic SMC (Yang & Kim), integral SMC (ISMC), PID, feedback linearization (FBL), Kanayama, MPC (local/sim only)
- **Navigation layer**: progress governor, A* rejoin on a lidar occupancy grid, CBF safety filter,
  actuation watchdog, push/obstacle recovery
- **Text writing**: the robot drives letter strokes (e.g. `ANISH`) on the floor

## Layout

| Path | What |
|---|---|
| `ros2_ws/src/smc_controller/` | ROS 2 package: `smc_node` (time-based tracking), `smc_nav` (navigation + recovery), control laws, planner, tests |
| `robot/cartographer/` | Cartographer configs, launch, `initpose_node.py` |
| `tools/` | Laptop scripts: `mp.sh` (hardware/vault), `carto.sh` (mapping/localization), `smc.sh` (controllers), joystick teleop, identification and plotting |
| `maps/` | Saved map `lab1` (.pgm/.yaml/.pbstream) |
| `runs/` | Logged runs (CSV) and plots |
| `rviz/` | RViz configs |
| `RUNBOOK.md` | Step-by-step operating guide |

The Hiwonder `mentorpi_description` package is not included (vendor meshes).

## How the robot is set up

- The laptop joins the robot hotspot; the robot is at `192.168.149.1` (`ssh pi@192.168.149.1`, key auth).
- All ROS runs **inside the Hiwonder Docker container `MentorPi`** on the Pi. Host folder
  `/home/pi/docker/tmp` is mounted in the container as `/home/ubuntu/shared`.
- Our code lives in an encrypted gocryptfs folder (`~/shared/anish_enc`), mounted at `/home/ubuntu/anish`
  inside the container only while unlocked. It must be unlocked after every power-on (`./mp.sh unlock`).
- ROS: `ROS_DOMAIN_ID=91`, FastDDS. Laptop terminals use `source env.sh`; the scripts force the same env.
- Hardware bring-up is Hiwonder's `ros2_ws/src/slam/launch/include/robot.launch.py`
  (motor board driver, odometry, IMU, lidar). The scripts stop the factory app bring-up first and kill
  Hiwonder `joystick_control` (busy-loops at 100% CPU).
- The motor board driver is patched to **not** send motor type / battery level on startup (these caused
  wheel runaway). If the wheels ever run away, power-cycle the robot.

### Start order (each in its own laptop terminal, from `tools/`)

1. `./mp.sh unlock` – unlock the code folder on the robot (once per power-on)
2. `./carto.sh localize lab1` – starts hardware bring-up if needed, then Cartographer on the saved map
3. `./smc.sh rviz` – set the robot pose with **2D Pose Estimate**
4. `./joy_teleop.py` – DS4 teleop (hold L1/L2; Circle = stop)
5. `./smc.sh nav controller:=smc` – load a controller (`smc|ismc|pid|fbl`)
6. `./smc.sh navgo` – start the figure-8; `./smc.sh plot` afterwards

Hardware only: `./mp.sh hw`. Stop everything: `./mp.sh killall`. Emergency stop: joystick Circle or `./mp.sh s`.
After code changes: `./smc.sh deploy` (pushes and builds on the robot). See `RUNBOOK.md` for details.

## Tests

```bash
cd ros2_ws/src/smc_controller
source /opt/ros/humble/setup.bash
PYTHONPATH=.:test:$PYTHONPATH python3 -m pytest -q -p no:anyio -p no:cacheprovider
```
