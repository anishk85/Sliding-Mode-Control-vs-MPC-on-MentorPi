# MentorPi SMC – Runbook

All commands run on the LAPTOP; heavy work runs on the robot. `cd ~/mentor_pi_smc/tools` first.
Emergency stop anytime: joystick **CIRCLE**, or `./mp.sh s`.

## Local MPC development (no Pi access)

MPC is available locally as an opt-in `controller:=mpc`; SMC remains the default.
See [MPC_LOCAL.md](MPC_LOCAL.md) for implementation, local tests, and fair-comparison notes.
Do not use the robot helper scripts for a local-only run. From the repository root:

```bash
cd ~/mentor_pi_smc
python3 tools/compare_mpc_smc.py --duration 63 --push 20 0 0.15 0.15
```

This uses no ROS/SSH and writes separate simulated SMC/MPC CSVs and a summary under
`runs/local_mpc/`. It prints the exact plotting command. Hardware MPC is not validated.

## 0. Power on
1. Robot ON (lidar plugged into Pi), wait ~1 min
2. Laptop WiFi → `HW-6764BE06`
3. Joystick DS4 into laptop USB (data cable)

## 1. Every session  (each in its own terminal; **Ctrl-C in a terminal stops that thing on the robot**)
| Terminal | Command | Ctrl-C does |
|---|---|---|
| T1 | `./mp.sh unlock` then `./carto.sh localize lab1` | stops Cartographer |
| T2 | `./smc.sh rviz` | closes RViz |
| T3 | `./joy_teleop.py` (hold **L1/L2** + sticks, CIRCLE = stop, D-pad = speed) | sends stop, exits |
| T4 | `./smc.sh load` (shows SMC log live) | **e-stop + unload SMC** |
| T5 | `./smc.sh ident` · `./smc.sh go` · `./smc.sh plot` | one-shot commands |

In RViz: **2D Pose Estimate** → click where robot is + drag heading → lidar dots must sit on walls.

## 2. SMC experiment (robot on floor, ~2 m clear)
| Command (T5) | What |
|---|---|
| `./smc.sh ident` | step test (moves ≤0.3 m) → measured ff_gain / delay (run BEFORE T4 load) |
| `./smc.sh go` | ▶ run figure-8 (stops itself) |
| `./smc.sh plot` | results + RMSE |
| T4: Ctrl-C, then `./smc.sh load controller:=pi` | PI baseline |
| T4: `./smc.sh load traj:=circle heading:=tangent period:=40` | other trajectories |

Hardware only (no Cartographer): `./mp.sh hw` (Ctrl-C stops hardware). Add `--bg` to any of these to run detached.


## 2b. Obstacle avoidance + push recovery (smc_nav)
| Terminal | Command | What |
|---|---|---|
| T4 | `./smc.sh nav` | load SMC + automatic relocalization + A* rejoin + CBF (stays open, Ctrl-C = e-stop + unload) |
| T5 | `./smc.sh navgo` | start figure-8 (size 1.0 m, 60 s/lap, 2 laps) |
| T5 | `./smc.sh navstop` | stop run (node stays loaded) |
| T5 | `./smc.sh plot` | plot latest run |
RViz (`./smc.sh rviz`): green = figure-8, **orange = A\* route**, red = driven, **magenta = obstacles robot sees**.
T4 log shows: `[track -> rejoin] PUSHED/OBSTACLE`, `A* route ...`, `REJOINED at s=... (left at ...)`.

During a push, the robot automatically routes back to the interrupted point on the original green path.
The custom scan/map percentage gate is **off by default** (`localization.require_map_match=false`).
`navgo` trusts the Cartographer pose you aligned in RViz; it does not require a 55% wall-match score.
Fresh pose, usable lidar with scan-time TF, brief settling, obstacle checks, and emergency stop remain required.
After a pose jump or sensor outage it holds zero velocity, waits for fresh data and scan stability,
then automatically returns to the same checkpoint and continues. No mode switch or second `navgo` is needed.
Pickup recovery now relies on Cartographer detecting/relocalizing the displacement against the saved map.
If Cartographer continues publishing a fresh but wrong pose after a pickup, the disabled score check
will not detect it or launch a custom global search; stop the run if the live scan/map alignment is wrong.
The saved map is displayed without live submaps, so a bad live scan cannot repaint it.

Use **saved-map localization** (`carto.sh localize lab1`), not mapping, for this demo. Initially use RViz
2D Pose Estimate to align lidar with walls; once `navgo` succeeds, disturbance recovery is automatic.
The robot must be back on the floor with a clear view of mapped walls. Missing/unusable lidar,
stale TF, or an unreachable checkpoint keep it stopped. Repeated geometry can confuse Cartographer;
this mode does not independently prove that its pose is correct.
Recovery timing depends on the view and Pi load; it is not a guaranteed fixed number of seconds.
If Cartographer has a fresh pose, recovery proceeds straight to A* after a short scan-stability
check (0.4 s of evidence). While held, T4 prints `RECOVERY:` every two seconds with
`pose=Cartographer, map-score gate=off`, validated scan age, and stability. Normal MS200 changes
in scan length/starting angle and delayed scan TF are handled automatically.
`DATA WAIT (route retained)` means a short data delay: output goes to zero but the A* route and
progress remain intact. Fresh data resumes that route without a new global search. Pose freshness
allows up to 0.5 s; continuous data loss beyond 1 s enters a full hold.
The old custom score gate/global search is retained only as an opt-in experiment; it is not active
in normal `smc.sh nav` or `smc.sh load` sessions.

Optional commands (not required during the demo): `./smc.sh navhealth` shows localization status;
`./smc.sh navpause` holds the current run, `./smc.sh navresume` resumes that operator pause.
`navstop` / CIRCLE / Ctrl-C end the run and never auto-resume. `navgo` starts a NEW run at the current pose;
it is rejected while a run is active or recovering. Reloading the node also discards that run's checkpoint.

Full demo startup, one terminal per item (run `cd ~/mentor_pi_smc/tools` in each):

1. T1: `./mp.sh unlock`, then `./carto.sh localize lab1` (leave open).
2. T2: `./smc.sh rviz`; set initial 2D Pose Estimate once.
3. T3: `./joy_teleop.py`; release the deadman before autonomous motion; CIRCLE aborts.
4. T4: `./smc.sh nav` (leave open for recovery messages).
5. T5: `./smc.sh navgo` once; disturb it and let it recover automatically. End with `./smc.sh navstop`.

After code updates: stop the old run, close T4 and T1, run `./smc.sh deploy`, then repeat the startup above.
For this controller-only score-gate change, leave localization/RViz/joystick open. Close T4 with Ctrl-C,
deploy if needed, reopen T4 with `./smc.sh nav`, then T5 `./smc.sh navgo` once with the floor clear.
Reloading T4 discards the old run; T5 creates a new trajectory at the current Cartographer pose.

## 2c. Disturbance tests (controller comparison)
Two modes. Use a NEW run_name every run.
| Mode | T4 command | Who corrects the disturbance |
|---|---|---|
| A. controller only | `./smc.sh nav controller:=smc laps:=1 trigger_dev:=99 run_name:=pull_smc` | only the controller (A* push-rejoin off; obstacle stop + CBF still on) |
| B. full stack | `./smc.sh nav controller:=smc laps:=1 run_name:=push_smc_full` | < 0.15 m: controller; bigger push: A* route, tracked by the same controller |
Repeat mode A with `controller:=pid` and `controller:=fbl`. T5: `./smc.sh navgo`, then `./smc.sh plot`.
Same disturbance each run (same lobe, same pull/push), battery >= 7.8 V.

## 3. Mapping (new map)
`./carto.sh start` → drive loop → `./carto.sh save lab2`

## 4. End
`./mp.sh lock` (or power off – locks automatically)

## Other
| Command | What |
|---|---|
| `./smc.sh deploy` | push + build code after changes |
| `./mp.sh killall` | **stop everything** (robot ROS + laptop teleop/rviz) → clean start |
| `./mp.sh status` / `./mp.sh vault` | what's running / lock state |
| `./carto.sh logs` · `./smc.sh logs` | live logs |
| `./carto.sh stop` | stop Cartographer (hardware stays) |
| `./mp.sh lidar` | lidar USB dropped ("no TF map->base_footprint", "waiting for data: scan") → restart lidar driver |
| `./teleop.sh --no-hw --force` | keyboard teleop (w/x/a/d/q/e, s=stop) |
