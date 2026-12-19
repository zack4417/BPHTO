# Reproducing the BPHTO experiments

[Record a simulation](#record-a-simulation) to generate trajectories with the current planner. The four synthetic scenarios require no downloads. The [paper results](#paper-results) section explains how to analyze an existing copy of the original experiment logs. Some simulator presets differ from the [published paper](https://doi.org/10.1109/TITS.2024.3498457), as detailed in [Table I and the current presets](#table-i-and-the-current-presets).

## Paper results

The original logs are separate from the source distribution. If you have a local copy, replace `/path/to/paper-logs` with the directory containing the experiment folders listed below. Run the analysis from the repository root with Python 3.10 or later, NumPy and Matplotlib. It runs without ROS 2 or the NGSIM input CSVs.

```bash
python3 experiments/analyze_archive.py /path/to/paper-logs --output-dir ../bphto-plots
```

Omit `--output-dir` for a numerical summary only. To include the two dynamic BTO ablations, supply a local directory containing the additional BTO logs.

```bash
python3 experiments/analyze_archive.py /path/to/paper-logs \
  --stats-dir /path/to/ros_ws/stats --output-dir ../bphto-plots
```

### Tables II and III

The paper archive contains three BPHTO cruise logs with a target speed of 15 m/s. The analysis follows the archived `performance_compare.py` scripts. It takes the first 350 rows, averages column 3 for speed and computes the mean and maximum of the absolute longitudinal jerk in column 10. All column indices in this guide are zero-based.

| Paper experiment | Log relative to `/path/to/paper-logs` | Mean speed (m/s) | Mean absolute jerk (m/s³) | Peak absolute jerk (m/s³) |
| --- | --- | ---: | ---: | ---: |
| Table II, static IDM | `IDM_DATA0_Static/PTO5_static_gamma02.txt` | 15.0155 | 0.3324 | 1.3984 |
| Table III, dynamic IDM | `IDM_DATA0_Dynamic/PTO3_gamma02.txt` | 15.0221 | 0.2475 | 0.9488 |
| Table III, NGSIM | `NGSIM_DATA0_CRUISE/cruise_gamma02_ngsim.txt` | 14.9966 | 0.2565 | 1.4632 |

**The static evaluation window matters.** Section VI-B1 describes 30 s. The static comparison script uses 350 cycles at 0.1 s, or 35 s, which reproduces the published values after rounding. The dynamic windows are 35 s for IDM and 28 s for NGSIM.

**BTO** is the single-trajectory ablation. With `--stats-dir`, the helper reads `New/Cruise/No-Time-Budget/BTO_gamma02.txt` and `New/NGSIM/No-Time-Budget/cruise/BTO_cruise_gamma02_ngsim.txt`. These recover the speed and jerk statistics for both BTO rows of Table III.

**Batch-MPC** optimizes several trajectories toward lane centers. Its original analysis computes jerk by differencing acceleration in column 6 and dividing by the time step. This requires 351 rows for 350 jerk samples. It uses column 10 for the chosen goal index.

The original static BTO log and the three Batch-MPC comparison logs are unavailable. See Tables II and III in the paper for those baselines.

### Figures 2 to 10

The helper draws five plots from the available signals. The linked examples were generated with both archives, including the optional BTO trace for Fig. 2. Input paths below refer to `/path/to/paper-logs`.

| Figure | Recorded data and interpretation | Output |
| --- | --- | --- |
| 2 | Dynamic IDM cruise, showing the path, heading and longitudinal jerk. The optional BTO log adds the second trace. | [idm_cruise.png](../docs/figures/idm_cruise.png) |
| 3 | First 200 rows of `IDM_DATA0_Dynamic_Repair/PTO5_repair_gamma05.txt`. Speed colors the path. The shaded construction area follows Section VI-C1. | [road_construction.png](../docs/figures/road_construction.png) |
| 4 | Scenario schematic illustrating the cut-in. | See the paper |
| 5–8 | First 240 rows of `NGSIM_DATA0_Cutin/PTO5_gamma02_ngsim_cutin.txt` and `PTO5_gamma02_safety_cutin.txt` in that directory. The panels show the path, speed, acceleration, jerk and headway. | [ngsim_cut_in.png](../docs/figures/ngsim_cut_in.png) |
| 9 | First 300 cycles of each `Disscussion/PTO{N}_gamma02_obs{M}.txt`. Column 12 stores seconds. Multiply by 1,000 for milliseconds. | [timing_experiment.png](../docs/figures/timing_experiment.png) |
| 10 | The NGSIM cruise log stores target lateral position in column 15. The archived lane mapping uses six 4 m intervals starting at −12 m. | [ngsim_target_lane.png](../docs/figures/ngsim_target_lane.png) |

**Cut-in.** The archived safety file stores headway in metres, ego speed and lead vehicle speed in columns 0–2. The lead changes from HV1 to HV2 at index 14, or 1.12 s. Acceleration is computed separately for each lead vehicle to avoid differencing across the switch. Headway falls below 20 m on 103 of 240 samples, with a minimum of 13.81 m.

**Timing.** Figure 9 uses a 50-point horizon. One sweep varies the number of candidate trajectories from 2 to 6 with five surrounding vehicles. The other varies the number of vehicles from 3 to 7 with five trajectories. These are archived measurements. A fresh run depends on the processor, build and runtime conditions.

**Lane choice.** The helper counts a frequent change when the target lane changes on both transitions in a three-sample window. It finds 3 such events in 350 NGSIM cycles (0.86%). It plots cycle numbers because the archived `plot_lane.py` spans 35 s while the NGSIM run spans 28 s. The 15-column IDM cruise logs lack the required lateral target. A candidate index alone cannot recover the target lane.

### Separate timing experiment

A separate set of timing logs covers a three-trajectory sweep with 3–6 obstacles. If you have these files, run the following command from the repository root.

```bash
python3 experiments/summarize_timing.py /path/to/timing-logs
```

This prints minimum, mean and maximum times from the first 1,000 samples of each `Disscussion/IDM_cruise_com_3tree_*obs.txt` log. These files use column 15 for seconds. Figure 9 uses the 300-cycle sweeps described above.

## Record a simulation

For the interactive 3D view, follow the [RViz2 launch guide](../README.md#rviz2-visualization). The [RViz2 video](../docs/media/bphto-rviz2-demo.mp4) shows excerpts captured from the running application. The commands below generate headless logs for quantitative comparison and a separate overhead replay.

Follow the [build instructions](../README.md) for Ubuntu 22.04 and ROS 2 Humble. Run the following from `ros_ws` after building. Each command starts the planner and simulator headlessly, copies both YAML files into a **new** output directory and stops after the requested number of planning cycles. Choose a fresh directory for every repeat.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 ../experiments/run_scenario.py cruise_IDM --steps 200 --record --output runs/idm
python3 ../experiments/run_scenario.py cruise_IDM --static --steps 300 --record --output runs/static
python3 ../experiments/run_scenario.py Racing_IDM --steps 100 --record --output runs/racing
python3 ../experiments/run_scenario.py merge_IDM --steps 25 --record --output runs/merge
```

The synthetic scenarios need no downloads. Racing and merging are additional test cases. The `merge_IDM` preset uses synthetic traffic. Figures 4–8 cover a separate NGSIM cut-in.

With Pycairo and FFmpeg installed (`python3-cairo` and `ffmpeg` on Ubuntu), replay one or more recordings in a new MP4 file.

```bash
python3 ../experiments/render_replay.py runs/idm runs/static --output runs/idm-comparison.mp4
```

### NGSIM inputs

Download the two processed files from the [authors' NGSIM folder](https://drive.google.com/drive/folders/1cgsOWnc4JTeyNdBN6Fjef2-J5HqjnWyX?usp=sharing). They derive from the [U.S. DOT I-80 trajectories](https://data.transportation.gov/Automobiles/Next-Generation-Simulation-NGSIM-Vehicle-Trajector/8ect-6jqj). Raw DOT records require conversion. The simulator reads headerless, comma-separated numeric rows in this order.

```text
vehicle_id, lateral_position, longitudinal_position, heading, length, width, lateral_velocity, longitudinal_velocity, time
```

Cruise starts at 250.00 s in `ngsim_data0.csv`. Racing starts at 511.12 s in `ngsim_data1.csv`. Each recording must cover the initial timestamp and the subsequent 0.08 s intervals. From the same sourced `ros_ws` shell, set the directory containing the CSVs and verify the files.

```bash
export BPHTO_NGSIM_DIR=/path/to/processed/ngsim
(cd "$BPHTO_NGSIM_DIR" && sha256sum ngsim_data0.csv ngsim_data1.csv)
```

The files used for verification produced the following SHA-256 hashes.

```text
4b01d76df71fbe5d928d7df37f9a631f8d87dd023af98e5c5d91549bf1d115e5  ngsim_data0.csv
c90955b74c071b50b991d0da78a09a2f57502575ad0f165056e73b54a99b801d  ngsim_data1.csv
```

```bash
python3 ../experiments/run_scenario.py cruise_NGSIM --steps 300 --record --output runs/ngsim-cruise
python3 ../experiments/run_scenario.py Racing_NGSIM --steps 100 --record --output runs/ngsim-racing
```

The runner also accepts `--ngsim-dir`. Without either setting, it looks in `ros_ws/src/bphto_simulator/bphto_simulator/`. With the verified cruise input, the current simulator reaches its 500 m endpoint after 349 cycles. Requesting 350 causes the runner to report an incomplete run. Use the archived 350-cycle log for Table III.

### Render the four demonstration scenarios

From `ros_ws`, use the four recordings below to recreate the [overhead replay](../docs/media/bphto-overhead-demo.mp4). Each recording keeps its simulated time step. The renderer draws schematic vehicles at the recorded positions and headings. The dashed blue lines show alternative plans, which can coincide when several candidates converge to the same path.

```bash
python3 ../experiments/render_replay.py runs/idm runs/static runs/merge \
  runs/ngsim-cruise --output runs/bphto-overhead-demo.mp4
```

### Table I and the current presets

The [planner YAML](../ros_ws/src/bphto/config.yaml) defines each scenario. `candidate_count` controls the number of maneuver goals. `longitudinal_offsets` and `lateral_offsets` are in metres. `target_speed` is in m/s. The initial barrier coefficient α₀ is stored in `barrier_coefficient`. [The planner](../ros_ws/src/bphto/src/planner.cpp) supplies additional limits and scoring rules. [The simulator](../ros_ws/src/bphto_simulator/bphto_simulator/highway_simulator.py) sets initial conditions and traffic. Keep `obstacle_count: 5` in the [simulator YAML](../ros_ws/src/bphto_simulator/config.yaml) because the planner reads five obstacles per message.

| Setting | Paper | Current release |
| --- | --- | --- |
| Planning horizon and step size | IDM 50 × 0.1 s, NGSIM 60 × 0.08 s | Same |
| Bézier degree, ranked vehicles, lateral perception | 10, 5, 8 m | Same in the default runs |
| Safety checking | Table I lists 5.5 m and 4 m | Goal clearance uses 5.6 m and 3 m. The solver uses 6 m and 5.5 m for the obstacle constraints. |
| Longitudinal range and speed limit | −500 to 1,000 m, 24 m/s | −500 to 1,500 m, 25 m/s |
| Longitudinal and lateral acceleration | −4 to 3 m/s², ±2 m/s² | Same |
| Longitudinal and lateral jerk | Table I gives ±2 and ±1.5 m/s³. Section VI-A2 specifies ±1.5 and ±1.0 for static and NGSIM runs, and ±0.9 and ±0.6 for dynamic IDM and merging. | ±0.9 and ±0.6 m/s³ across presets |
| Trajectory evaluation | Table I lists five weights, `[200, 20, 40, 20, 20]` | YAML lists speed, jerk, lateral error and safety weights `[200, 20, 20, 40]`. The selector applies additional safety and lane-holding logic. |

Dynamic `cruise_IDM` starts at (0, −5) m. The paper's dynamic cruise starts at (−40, 0) m and its construction case at (0, 5) m. When the first proposed longitudinal goal is between 148 m and 500 m, the planner sets the lower lateral goal bound to 0 m. This rule applies across presets. Figure 3 shows the opposite side closed. Static cruise starts at (−20, 0) m with a speed of 15.2 m/s in the simulator. The paper specifies 15 m/s. These differences affect trajectories even with the same number of cycles.

### Outputs and diagnostics

Each run saves the effective YAML files under `src/`, planner messages in `planner.log`, numeric logs and a `summary.json` after successful validation. The text logs are whitespace-delimited and have no header.

| File | Contents |
| --- | --- |
| `state.txt` | One row per cycle. Columns 0–2 hold x, y and heading. Columns 3 and 4 repeat commanded speed. Columns 5–7 hold yaw rate and the finite differences of speed and yaw rate. Columns 8–11 hold longitudinal and lateral acceleration and jerk. Columns 12–15 hold solver CPU seconds, cycle, selected candidate index and integer lateral target. |
| `trajectory.txt` | One block of 50 or 60 rows per cycle for the selected candidate. Columns are x, y, speed, longitudinal and lateral acceleration, then longitudinal and lateral jerk. |
| `safety.txt` | Five dimensionless obstacle margins, followed by the cycle number plus one and a reserved zero. The archived Fig. 8 safety file uses a different schema. |
| `frames.jsonl` | Added by `--record`. Each line contains simulation time, ego state, traffic, all candidate paths, the selected index and an overlap flag. |

The [run summaries](../docs/media/measurements.json) include speed, jerk, solver CPU time and simulator diagnostics. The logged margin is `h = (Δx / 2.91)² + (Δy / 2.0)² − 1`, with distances in metres. The overlap flag uses 1 m radius buffers for the ego vehicle and its five ranked neighbors.

## Verification

From a built and sourced `ros_ws`, run the first command for all four synthetic cases or the second for all six cases.

```bash
python3 ../experiments/check_scenarios.py
python3 ../experiments/check_scenarios.py --ngsim-dir "$BPHTO_NGSIM_DIR"
```

Run `python3 ../experiments/check_rviz.py` for a separate test of the marker and TF messages. See the [RViz2 display guide](../ros_ws/README.md#rviz2-displays) for details.

The smoke test uses temporary directories and a separate local ROS domain per case. It checks finite values, one safety record per state and the expected trajectory length. It requires at least 100 cycles per case, or 25 for IDM merge. It leaves existing configuration and logs untouched.

On Ubuntu 22.04 with ROS 2 Humble and GCC 11, we compared 525 cycles and 28,250 trajectory samples against the original implementation. All values except CPU time matched at the recorded precision with the inputs above. Different compilers and floating-point optimizations can affect fresh runs.

A second comparison against the release before the package rename covered all 1,025 cycles of the six headless scenarios. The traffic recordings, candidate paths, selected trajectory logs and safety logs matched exactly. State logs matched after excluding solver CPU time.
