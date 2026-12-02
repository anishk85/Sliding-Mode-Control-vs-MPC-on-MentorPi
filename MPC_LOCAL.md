# Local MPC preparation

No robot access or deployment is needed for the commands below. `controller=smc`
is still the default. Existing localization, A*, CBF, watchdog and text-writing
supervisors are retained. MPC is an opt-in tracker for **diff/unicycle drive only**.

## Run a local comparison

From the laptop repository root, using Python with NumPy/SciPy installed:

```bash
cd ~/mentor_pi_smc
python3 tools/compare_mpc_smc.py --duration 63
```

With a repeatable displacement at 20 seconds (world dx, dy in metres; yaw in radians):

```bash
python3 tools/compare_mpc_smc.py --duration 63 --push 20 0 0.15 0.15
```

Both controllers get identical reference trajectories, initial poses, sensor-noise
seeds, command limits, compensation and disturbances. The default simulated plant
uses the repository's identified delay/lag/gain/skid coefficients. `--plant ideal`
selects unicycle kinematics; `--noise 0` removes pose noise. The script does not
instantiate ROS nodes, publish commands, source robot helpers or use SSH.

Each run creates a new `runs/local_mpc/<timestamp>/` directory containing
`smc.csv`, `mpc.csv`, and `summary.json` (settings, model parameters, completion
status and metrics). Existing experiment directories are not overwritten.
The script prints the exact local plotting command, for example:

```bash
python3 tools/plot_smc.py runs/local_mpc/<timestamp>/smc.csv runs/local_mpc/<timestamp>/mpc.csv
```

Metrics include position RMSE/max error, wrapped heading RMSE, velocity and yaw-rate
total variation **separately**, RMS commands, solver time and whole controller-step
time. Logs retain the existing pose/reference/command columns and append
`ctrl_solve_ms`, `ctrl_iterations`, `ctrl_cost`, `ctrl_status`, `ctrl_step_ms`.
MPC's `sx/sy/sth` are zero: it has no sliding surface. Those columns are not MPC costs.
The plotter also accepts old CSVs and navigation logs with string-valued `mode` fields.
Use `--mode track` to filter navigation tracking samples; this is not comparable
to a complete time-based trial unless the phase selection is explicitly reported.

The offline comparison is **time-based trajectory tracking**, not the full
navigation/localization/obstacle supervisor. It is a development check, not a
hardware benchmark or evidence that MPC is universally better than SMC.

## Run local tests

MPC mathematics and numerical simulation only (no ROS environment required):

```bash
cd ~/mentor_pi_smc
PYTHONPATH=ros2_ws/src/smc_controller:$PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest ros2_ws/src/smc_controller/test/test_mpc.py -q
```

Full package tests, including node-method integration using mock publishers:

```bash
source /opt/ros/humble/setup.bash
cd ~/mentor_pi_smc
PYTHONPATH=ros2_ws/src/smc_controller:$PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest ros2_ws/src/smc_controller/test -q
```

These tests do not start a ROS graph or talk to the Pi.

## Controller implementation

`smc_controller/mpc.py` implements receding-horizon nonlinear MPC using SciPy
L-BFGS-B with analytic gradients and a shifted warm start. State is `[x,y,yaw]`;
inputs are forward velocity and yaw rate, with zero lateral command. Prediction:

```text
x[k+1]   = x[k]   + dt * v[k] * cos(yaw[k])
y[k+1]   = y[k]   + dt * v[k] * sin(yaw[k])
yaw[k+1] = yaw[k] + dt * w[k]
```

Cost penalizes world position/yaw error, departure from reference input, and input
changes, with an increased terminal tracking cost. `v`/`w` have hard box limits;
input changes have a **soft cost, not hard acceleration constraints**. Predictions
do not model motor dynamics or obstacles internally. Shared compensation and the
navigation node's existing obstacle/safety filter remain outside the optimizer.

Defaults: 15 prediction intervals × 0.1 seconds = 1.5-second preview, re-solved on
every control tick. The timed runner previews its actual future trajectory. Nav
previews the currently selected reference or A* route and caps preview at path ends
and text corners; existing turn-in-place overrides remain in charge there.
The final filtered/compensated command is fed back to MPC in model units.

Solver budget is 15 ms by default in the ROS nodes, checked cooperatively during
optimization. It is **not a hard realtime deadline**. A finite bounded best iterate
can be used after partial progress, labeled `time_limit` or `iteration_limit` rather
than `converged`. Invalid data, solver errors, or timeout before any progress return
zero and stop the node's run before turn overrides. The offline script defaults to
`--mpc-budget 0` for repeatable solver results; use `--mpc-budget 0.015` to exercise
the runtime budget on the laptop. Neither setting establishes Pi timing capability.

Parameters are `mpc.horizon`, `mpc.prediction_dt`, `mpc.q`, `mpc.r`, `mpc.rd`,
`mpc.terminal_scale`, `mpc.max_iterations`, `mpc.max_solve_time`, `mpc.ftol`.
See `ros2_ws/src/smc_controller/config/smc_params.yaml` for values. Both launch files
expose `mpc_horizon`, `mpc_dt`, `mpc_budget`; other weights can be set via ROS parameter
files/direct node parameters. Launch selection is `controller:=mpc` versus
`controller:=smc`. `drive:=holonomic controller:=mpc` fails explicitly, not silently
falling back to SMC.

## Later hardware comparison — not performed here

After explicitly choosing to deploy and validating MPC timing on the Pi, use the
same launcher and change only `controller:=smc` / `controller:=mpc`. Do not run both
controllers at once. Keep path size/period, starting pose, command limits, sensor
processing, compensation and safety settings identical. Nav's existing `anchor`
option can hold the same world reference across trials. Use distinct run names.

Start with a clear-floor, low-speed trial with emergency stop available. Check
solver status, total step time, sensor age and deadline misses before disturbances.
Report completion/failures, CBF interventions and rejoin phases as well as error;
do not compare a recovery-inclusive run against clean tracking alone. Repeat trials
and report spread, not only the best run. No physical MPC tracking or recovery has
been verified by this local preparation.
