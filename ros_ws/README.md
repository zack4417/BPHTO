# BPHTO ROS 2 workspace

Follow the [build instructions](../README.md#install-and-build) and source `install/setup.bash` in each new terminal. The [RViz2 launch command](../README.md#rviz2-visualization) works from any directory with the installed workspace sourced. Run the separate `ros2 run` commands and experiment scripts from `ros_ws` so that they find the source YAML files.

## Packages and data flow

| Package | Role |
| --- | --- |
| [bphto](src/bphto) | [planner.cpp](src/bphto/src/planner.cpp) predicts nearby traffic, generates maneuver goals and selects the next command. [trajectory_optimizer.cpp](src/bphto/src/trajectory_optimizer.cpp) builds the Bernstein basis and solves the trajectory batch with over-relaxed ADMM. |
| [bphto_simulator](src/bphto_simulator) | [highway_simulator.py](src/bphto_simulator/bphto_simulator/highway_simulator.py) advances IDM traffic or replays NGSIM. [rviz_visualization.py](src/bphto_simulator/bphto_simulator/rviz_visualization.py) publishes the traffic observation and corresponding planned trajectories together. |
| [msgs_car](src/msgs_car/msg) | The simulator publishes [States](src/msgs_car/msg/States.msg) on `ego_vehicle_obs`. The planner replies with [Controls](src/msgs_car/msg/Controls.msg) on `ego_vehicle_cmds`, including the selected index and all paths in goal order. |

The first observation is the ego vehicle, followed by the five ranked neighbors. In the reply, `goals` is the candidate count and `index` is the zero-based selection. Each candidate occupies a contiguous block of `len(batch.poses) / goals` samples. The simulator applies speed `v` and yaw rate `w` from sample 1 of the selected path. Sample 0 is the measured state.

## RViz2 displays

The [launch file](src/bphto/launch/rviz.launch.py) starts the three processes and loads [highway.rviz](src/bphto/rviz/highway.rviz). It uses installed copies of the YAML files. Rebuild after changing the source presets. The terminal prints the run directory containing the effective settings under `src/` and the numeric logs under `runs/<scenario>/`.

| ROS topic | Type | Contents |
| --- | --- | --- |
| `/visualization_marker_array` | `visualization_msgs/msg/MarkerArray` | Lane boundaries, traffic, nearby speeds, candidate paths, selected endpoint and velocity arrow. The simulator adds a warning while it detects a buffer overlap. |
| `/visualization_marker_ev_array` | `visualization_msgs/msg/MarkerArray` | Ego body, speed and visual envelope. The envelope is independent of the planner’s barrier and the simulator’s overlap check. |
| `/tf` | `tf2_msgs/msg/TFMessage` | Transform from `map` to `base_link` at the ego pose. |

The preset uses `map` as the fixed frame and tracks `base_link` with an Orbit camera. The default view frames the candidate paths and hides the side panels. To change the camera, choose **Panels → Add New Panel → Views**, expand the dock if hidden, then select **Original BPHTO camera** or **Overhead**. The display uses schematic vehicle boxes and nominal lane spacing of 3.75 m for IDM and 4 m for NGSIM.

If the view is empty, choose **Panels → Add New Panel → Displays** and check that both MarkerArray displays are enabled. The simulator waits for both subscriptions before starting. In a second sourced shell with the same ROS domain, check the running nodes and publishing rate.

```bash
ros2 node list
ros2 topic hz /visualization_marker_array
```

Use a graphical session for RViz2. On a machine without a display, `python3 ../experiments/check_rviz.py` starts the planner and simulator with a test subscriber and verifies ten synchronized frames. It checks marker IDs, path lengths, the selected endpoint, finite coordinates and the ego transform.

The visualization adapts the original BPHTO-TITS24 highway markers and camera configuration. It uses a shared timestamp and removes markers for traffic that leaves the scene.

## Migrating existing scripts

Rebuild and source the new workspace in a fresh terminal. The ROS node names, topic names and `msgs_car` message types are unchanged. Update scripts that call packages or read YAML directly.

| Previous name | Current name |
| --- | --- |
| `ros2 run mpc_car_batch mpc_node` | `ros2 run bphto bphto_planner` |
| `ros2 run highway_car highway_node2` | `ros2 run bphto_simulator highway_simulator` |
| `src/mpc_car_batch/config.yaml` | [src/bphto/config.yaml](src/bphto/config.yaml) |
| `src/highway_car/config.yaml` | [src/bphto_simulator/config.yaml](src/bphto_simulator/config.yaml) |
| `goal`, `gamma`, `v_g` | `candidate_count`, `barrier_coefficient`, `target_speed` |
| `x_g`, `y_delta`, `pos_limits` | `longitudinal_offsets`, `lateral_offsets`, `position_limits` |
| `file`, `file_mpc`, `file_safety` | `state_log`, `trajectory_log`, `safety_log` |
| `num_obs` | `obstacle_count` |

Keep the processed NGSIM files outside the source tree and set `BPHTO_NGSIM_DIR` to their location. The [offline renderer](../experiments/render_replay.py) accepts recordings from both directory layouts.

## Formatting

From `ros_ws`, check the C++ and Python code with the Google style settings.

```bash
clang-format --dry-run --Werror src/bphto/src/*.cpp src/bphto/include/bphto/*.h
yapf --style google --diff --recursive src/bphto_simulator src/bphto/launch ../experiments
```
