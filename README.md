# AAE51 UAV Altitude Control Benchmark — Code and Data

This repository contains the simulation code, flight logs, analysis scripts and summary data used in the AAE51 Group 32 interim report.

## Scope

The final benchmark contains **42 automated flights** in PX4 v1.13 SITL + Gazebo + MAVROS + ROS Noetic:

- 7 controller configurations: PID, DOB-PID, SMC-sign, SMC-saturation, SMC-tanh, STSMC+DOB and MPC.
- 2 tasks: 40 s steady hover and a two-lap square trajectory.
- 3 repetitions for every controller/task combination.
- Each flight script performs pre-setpoint streaming, OFFBOARD switching, arming, take-off, mission execution, AUTO.LAND and disarm waiting.

No external wind, force, mass/thrust mismatch, delay, sensor noise injection or actuator saturation was added in this batch. The DOB estimate in nominal flight should therefore be interpreted as internal model/bias compensation, not as measured rejection of an external disturbance.

## Directory layout

```text
fyp_batch/
  fyp_flight.py          # Unified flight node and controller implementations
  run_batch.sh           # 7 x 2 x 3 automated batch runner
  fyp_cleanup.sh         # Stop stale PX4/Gazebo/ROS processes
  fyp_bg_px4.sh          # Headless PX4 SITL/Gazebo launcher
  fyp_bg_mavros.sh       # MAVROS launcher
  fyp_start_px4.sh       # Foreground PX4 helper
  fyp_start_mavros.sh    # Foreground MAVROS helper
  wait_batch.sh          # Batch completion helper
  deploy.sh              # Copy scripts into WSL runtime directory
  analyze_fyp.py         # Recompute metrics, tables and figures from CSVs
  fyp_data/              # 42 formal high-rate flight CSVs (3 reps x 7 controllers x 2 tasks)
  analysis_out/          # Per-run metrics, summary tables and report figures

early_tests/
  offboard_height_pid.py # Early command-line PID gain-screening node
  controller_flight.py   # Earlier multi-controller implementation
  data/pid_log.csv       # Low-rate PID tuning log used for the tuning-history table
  data/*rsmoke*.csv      # One pre-batch smoke flight; excluded from formal n=3 statistics

reference_verification/
  literature_matrix.csv  # Literature matrix used during report preparation
  crossref_candidates.*  # Bibliographic verification outputs
  verify_refs.py         # Reference-checking script
```

The early PID log was recorded at a lower sampling rate and is used only to document the tuning process. It is not mixed with the final n=3 batch statistics.

## Reproduction environment

- Windows host with WSL2 and Ubuntu 20.04.
- ROS Noetic and a catkin workspace containing MAVROS.
- PX4 Autopilot v1.13 built for `px4_sitl_default` with Gazebo and the Iris quadrotor model.
- MAVROS endpoint used during testing: `udp://:14540@127.0.0.1:14580`.
- Python 3 with NumPy, SciPy and Matplotlib. SciPy is used by the optional L-BFGS-B MPC solver path; offline analysis uses Matplotlib. The flight node also uses ROS and MAVROS message packages.

The shell scripts use their own directory as the default runtime directory. In the original WSL image, this directory was `/home/adl/offboard_pid`; `adl` is only that machine's Linux username and is not a package name or required account. If your WSL username or workspace is different, either clone/copy this folder to your preferred location or set the optional variables below:

- `FYP_RUNTIME_DIR`: directory containing `fyp_flight.py`, shell scripts, `fyp_data/` and `logs/`.
- `PX4_DIR`: PX4-Autopilot source directory (default: `$HOME/PX4-Autopilot`).
- `CATKIN_SETUP`: MAVROS/catkin workspace setup file (default: `$HOME/catkin_ws/devel/setup.bash`).
- `FYP_DATA_DIR`: CSV directory used by `wait_batch.sh` (default: `$FYP_RUNTIME_DIR/fyp_data`).

## Run the batch

Inside WSL:

```bash
cd "$HOME/offboard_pid"   # or the directory where this package was copied

bash fyp_cleanup.sh
bash fyp_bg_px4.sh
bash fyp_bg_mavros.sh

# Wait until /mavros/state reports connected: True, then run:
bash run_batch.sh 3

python3 analyze_fyp.py fyp_data analysis_out
```

From Windows PowerShell, the batch can be started with:

```powershell
wsl -d Ubuntu-20.04 -- bash -lc 'cd "$HOME/offboard_pid" && bash run_batch.sh 3'
```

## Output metrics

`analyze_fyp.py` writes:

- `per_run_metrics.csv`: one row per flight.
- `summary_by_config.csv`: mean and sample SD across three repetitions.
- PNG figures for altitude RMSE, error time series, horizontal traces, correction activity and solver time.

The altitude error convention is `e = z_d - z`. A negative mean bias therefore means that the measured altitude was, on average, above the target.

## Notes for readers

- Horizontal XY RMSE is retained to document trajectory completeness, but the horizontal PX4 loops were unchanged. It is not a fair ranking metric for the altitude controllers.
- The correction signal is an incremental altitude setpoint offset in metres (`z_sp = z + corr`), not motor thrust, current or energy consumption.
- Mean and SD with `n=3` are descriptive run-to-run statistics, not significance tests.
- Real-vehicle tests, bounded disturbance injection, delay/mismatch tests and actuator-level logging remain future work.
