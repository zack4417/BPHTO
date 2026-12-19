"""Run BPHTO in synthetic IDM traffic or recorded NGSIM traffic with ROS 2."""

import os
import pathlib

from matplotlib import patches
import matplotlib.pyplot as plt
from msgs_car import msg as vehicle_msgs
import numpy as np
import rclpy
from rclpy import executors
from rclpy import node
from shapely import geometry
import yaml

_VEHICLE_LENGTH = 5.6
_VEHICLE_WIDTH = 2.9
_IDM_END_X = {"cruise_IDM": 501, "Racing_IDM": 800}
_IDM_SCENARIOS = (*_IDM_END_X, "merge_IDM")


class HighwaySimulator(node.Node):
    """Advance traffic once per planner command and publish the next state."""

    def __init__(self, name: str):
        super().__init__(name)
        with open("src/bphto/config.yaml", encoding="utf-8") as f:
            planner = yaml.safe_load(f)
        with open("src/bphto_simulator/config.yaml", encoding="utf-8") as f:
            highway = yaml.safe_load(f)

        self.scenario_name = planner["setting"]
        scenario = planner["configuration"][self.scenario_name]
        self.time_step = float(scenario.get("time_step", 0.1))
        self.obstacle_count = highway["obstacle_count"]
        if self.obstacle_count != 5:
            raise ValueError("The BPHTO planner expects five ranked vehicles.")
        self._stationary_traffic = highway["obstacles"] == "static"
        self._replay_ngsim = self.scenario_name not in _IDM_SCENARIOS

        # Each row is [x, y, vx, vy]. The first row describes the ego vehicle.
        self.vehicle_states = np.zeros((self.obstacle_count + 1, 4))
        if self._replay_ngsim:
            self._initialize_ngsim_replay()
        else:
            self._initialize_idm_traffic()

        self._cycle = 0
        self.buffer_overlap = False
        self._trajectory_command = None
        self.ego_heading = 0.0
        self._previous_heading = 0.0
        self._window_start = -10
        self._window_end = 130
        self._rviz = None
        if os.environ.get("BPHTO_RVIZ") == "1":
            from bphto_simulator.rviz_visualization import HighwayVisualization
            self._rviz = HighwayVisualization(self)
        self._wait_for_rviz = os.environ.get("BPHTO_RVIZ_WAIT") == "1"
        self._use_matplotlib = (self._rviz is None and
                                os.environ.get("BPHTO_HEADLESS") != "1")
        if self._use_matplotlib:
            self._figure = plt.figure(0, figsize=(20, 10))
            self._history_x = []
            self._history_y = []

        self._state_publisher = self.create_publisher(vehicle_msgs.States,
                                                      "ego_vehicle_obs", 10)
        self.create_subscription(vehicle_msgs.Controls, "ego_vehicle_cmds",
                                 self._on_trajectory_command, 10)
        # Pace the live 3D view at the scenario rate. Headless runs advance
        # as soon as the next command arrives.
        period = self.time_step if self._rviz else 0.001
        self.create_timer(period, self._advance_simulation)
        self.get_logger().info(
            f"Starting highway simulation for {self.scenario_name}")

    def _initialize_idm_traffic(self) -> None:
        """Set the initial lane positions and reference speeds."""
        if self.scenario_name == "merge_IDM":
            self.vehicle_states[0] = [-20, 0, 15.0, 0.0]
            lanes = [-7.5, -3.75, 0]
            positions = [-10, 25, 60, 70, 85, 100, 130, 110, 160]
            speeds = [10, 8, 12, 9.5, 8.5, 9.0, 8.0, 8.5, 9.2]
        elif self._stationary_traffic:
            self.vehicle_states[0] = [-20, 0, 15.2, 0.0]
            lanes = [-7.5, -3.75, 0, 3.75, 7.5]
            positions = [-20, 40, 100, 130, 10, 75, 150, 190, 220, 160]
            speeds = [11, 8.0, 9.5, 22, 28.5, 8.5, 7.0, 9.0, 21.5, 29.0]
        else:
            self.vehicle_states[0] = [0, -5, 15.0, 0.0]
            lanes = [-11.25, -7.5, -3.75, 0, 3.75, 7.5]
            if self.scenario_name == "Racing_IDM":
                positions = [
                    -10, 25, 60, 40, -20, 155, 70, 105, 120, 10, 80, 290, 130,
                    140, 180, 160, 105, 195
                ]
                speeds = [
                    10, 11, 8.0, 9.5, 22, 28.5, 7.5, 8.5, 7.0, 9.0, 21.5, 29.0,
                    10.0, 9.5, 7.2, 9.5, 20, 27.5
                ]
            else:
                positions = [
                    -10, 25, 60, 40, -20, 55, 70, 105, 120, 10, 80, 190, 130,
                    140, 180, 160, 205, 95
                ]
                speeds = [
                    10, 11, 8.0, 9.5, 18.5, 22, 7.5, 8.5, 7.0, 9.0, 18.5, 19.0,
                    10.0, 9.5, 7.2, 9.5, 15, 20.5
                ]

        # Traffic rows are [x, y, vx, vy, ranking score, heading].
        self.other_vehicles = np.zeros((len(positions), 6))
        self.other_vehicles[:, 0] = positions
        self.other_vehicles[:, 1] = np.tile(lanes, len(positions) // len(lanes))
        self._rank_nearby_vehicles(_VEHICLE_LENGTH / 2)
        # The reference speeds are indexed by rank in the archived experiments.
        self._reference_speeds = speeds
        self.other_vehicles[:, 2] = speeds
        self.vehicle_states[1:] = self.other_vehicles[:self.obstacle_count, :4]

    def _initialize_ngsim_replay(self) -> None:
        """Load the I-80 recording and scenario-specific offsets."""
        if self.scenario_name == "cruise_NGSIM":
            filename = "ngsim_data0.csv"
            self._recording_start = 250.0
            self._lateral_origin = 10.7
            self.vehicle_states[0] = [70, 6, 15.0, 0.0]
        else:
            filename = "ngsim_data1.csv"
            self._recording_start = 511.12
            self._lateral_origin = 11.7
            self.vehicle_states[0] = [-5, -2, 15.0, 0.0]

        data_dir = os.environ.get("BPHTO_NGSIM_DIR",
                                  "src/bphto_simulator/bphto_simulator")
        path = pathlib.Path(data_dir) / filename
        if not path.is_file():
            raise FileNotFoundError(
                f"Missing NGSIM scenario file {path}. See the repository "
                "README.")
        self._ngsim_records = np.loadtxt(path, delimiter=",", ndmin=2)
        if self._ngsim_records.shape[1] < 9:
            raise ValueError(f"Expected at least nine columns in {path}.")
        self._load_ngsim_frame(0.0)

    def _load_ngsim_frame(self, elapsed: float) -> None:
        """Map recorded positions and velocities into highway coordinates."""
        timestamp = np.round(elapsed + self._recording_start, 2)
        frame = self._ngsim_records[self._ngsim_records[:, 8] == timestamp]
        if len(frame) < self.obstacle_count:
            raise ValueError(f"Too few NGSIM vehicles at {timestamp:.2f} s.")
        self.other_vehicles = np.zeros((len(frame), 8))
        self.other_vehicles[:, 0] = frame[:, 2]
        self.other_vehicles[:, 1] = frame[:, 1] - self._lateral_origin
        self.other_vehicles[:, 2] = frame[:, 7]
        self.other_vehicles[:, 3] = frame[:, 6]
        self.other_vehicles[:, 5] = np.pi / 2 - frame[:, 3]
        self.other_vehicles[:, 6:8] = frame[:, 4:6]
        self._rank_nearby_vehicles(_VEHICLE_LENGTH / 2)
        self.vehicle_states[1:] = self.other_vehicles[:self.obstacle_count, :4]

    def _rank_nearby_vehicles(self, offset: float) -> None:
        """Prioritize nearby traffic ahead of the ego vehicle."""
        x = self.other_vehicles[:, 0]
        y = self.other_vehicles[:, 1]
        dx = x - self.vehicle_states[0, 0]
        dy = y - self.vehicle_states[0, 1]
        behind = -x + self.vehicle_states[0, 0] - offset
        penalty = (behind / (abs(behind) + 0.0001) + 1) * 10000
        score = np.sqrt(dx**2 + dy**2) + penalty
        self.other_vehicles[:, 4] = np.where(abs(dy) < 8, score, np.inf)
        self.other_vehicles = self.other_vehicles[
            self.other_vehicles[:, 4].argsort()]

    def _update_idm_speeds(self) -> None:
        """Apply the Intelligent Driver Model in the current vehicle order."""
        max_acceleration = 3
        max_deceleration = 4
        comfortable_braking = 3
        for i, vehicle in enumerate(self.other_vehicles):
            x, y, speed = vehicle[:3]
            target = self._reference_speeds[i]
            leader = None
            min_distance = 10000
            for candidate in self.other_vehicles:
                distance = candidate[0] - x
                if candidate[1] == y and 0 < distance < min_distance:
                    min_distance = distance
                    leader = candidate

            if leader is None:
                acceleration = max_acceleration * (1 - (speed / target)**4)
                acceleration = min(acceleration, max_acceleration)
            else:
                # Keep the original one-sided lateral test for ego interactions.
                ego = self.vehicle_states[0]
                if y - ego[1] <= _VEHICLE_WIDTH and x < ego[0] < leader[0]:
                    leader = ego
                speed_delta = speed - leader[2]
                gap = leader[0] - x - _VEHICLE_LENGTH
                braking = 2 * np.sqrt(max_deceleration * comfortable_braking)
                desired_gap = 1 + speed + speed * speed_delta / braking
                acceleration = max_deceleration * (1 - (speed / target)**4 -
                                                   (desired_gap / gap)**2)
                acceleration = max(acceleration, -max_deceleration)
            vehicle[2] += acceleration * self.time_step

    def _advance_idm_traffic(self) -> None:
        """Move synthetic vehicles and select the next observed obstacles."""
        if self._stationary_traffic:
            self.other_vehicles[:, 2:4] = 0
        else:
            self._update_idm_speeds()
        self.other_vehicles[:, :2] += self.other_vehicles[:,
                                                          2:4] * self.time_step
        self._rank_nearby_vehicles(_VEHICLE_LENGTH)
        self.vehicle_states[1:] = self.other_vehicles[:self.obstacle_count, :4]

    def _recycle_trailing_vehicles(self) -> None:
        """Reintroduce vehicles that have fallen behind the highway window."""
        for i, vehicle in enumerate(self.other_vehicles):
            if vehicle[0] < self._window_start - 6:
                vehicle[0] = self._window_end + 5 + vehicle[2]
                vehicle[2] -= 2 * (i % 2)
                if self.scenario_name in ("merge_IDM", "cruise_IDM"):
                    vehicle[0] += 15 * (i % 3)

    def _check_buffer_overlap(self) -> bool:
        """Check overlaps using the simulator's unit-radius buffers."""
        ego = geometry.Point(*self.vehicle_states[0, :2]).buffer(1)
        for vehicle in self.other_vehicles[:self.obstacle_count]:
            obstacle = geometry.Point(*vehicle[:2]).buffer(1)
            if ego.intersects(obstacle):
                overlap = ego.intersection(obstacle)
                if len(overlap.exterior.coords) >= 10:
                    return True
        return False

    def _on_trajectory_command(self, command: vehicle_msgs.Controls) -> None:
        """Match the returned plan to the observation that produced it."""
        self._trajectory_command = command
        if self._rviz is not None:
            self._rviz.publish(self.vehicle_states[0], self.ego_heading,
                               self.other_vehicles, command,
                               self.buffer_overlap)
            if not self._replay_ngsim:
                self._recycle_trailing_vehicles()

    def _advance_simulation(self) -> None:
        """Publish one initial state, then advance only on new controls."""
        if self._cycle == 0:
            if self._rviz and self._wait_for_rviz and not self._rviz.ready():
                return
            if not self._state_publisher.get_subscription_count():
                return
        elif self._trajectory_command is None:
            return

        ego = self.vehicle_states[0]
        if self.scenario_name == "merge_IDM":
            if ego[1] < -8.7:
                return
        elif ego[0] >= _IDM_END_X.get(self.scenario_name, 500):
            return

        if self._use_matplotlib:
            self._history_x.append(ego[0])
            self._history_y.append(ego[1])
            if self._cycle:
                self._draw_matplotlib_frame()

        command = self._trajectory_command
        speed = ego[2] if command is None else command.v
        yaw_rate = 0.0 if command is None else command.w
        self.ego_heading += yaw_rate * self.time_step
        ego[2] = speed * np.cos(self.ego_heading)
        ego[3] = speed * np.sin(self.ego_heading)
        ego[:2] += ego[2:4] * self.time_step

        self._cycle += 1
        if self._replay_ngsim:
            self._load_ngsim_frame(self._cycle * self.time_step)
        else:
            self._advance_idm_traffic()

        self.buffer_overlap = self._check_buffer_overlap()
        self._publish_vehicle_states()
        self._trajectory_command = None
        # RViz needs this exact traffic frame until the planner responds.
        if not self._replay_ngsim and self._rviz is None:
            self._recycle_trailing_vehicles()

    def _publish_vehicle_states(self) -> None:
        """Publish the position, velocity, and ego heading expected by BPHTO."""
        state = vehicle_msgs.States()
        state.x = self.vehicle_states[:, 0].tolist()
        state.y = self.vehicle_states[:, 1].tolist()
        state.vx = self.vehicle_states[:, 2].tolist()
        state.vy = self.vehicle_states[:, 3].tolist()
        state.psi = [self.ego_heading] * self.obstacle_count
        state.psidot = (self.ego_heading -
                        self._previous_heading) / self.time_step
        self._previous_heading = self.ego_heading
        self._state_publisher.publish(state)

    def _draw_candidate_trajectories(self, axes) -> None:
        """Draw the candidate trajectories and highlight the chosen maneuver."""
        poses = self._trajectory_command.batch.poses
        x = np.array([pose.position.x for pose in poses])
        y = np.array([pose.position.y for pose in poses])
        # The planner publishes one complete horizon per candidate, in order.
        candidates = self._trajectory_command.goals
        horizon = len(poses) // candidates
        for i in range(candidates):
            start = i * horizon
            end = start + horizon
            segment = slice(start + 1, end)
            if i != self._trajectory_command.index:
                axes.plot(x[segment], y[segment], alpha=0.35)
                continue
            axes.plot(x[segment],
                      y[segment],
                      alpha=0.8,
                      linestyle="--",
                      linewidth=2,
                      color="red")
            axes.scatter(x[end - 1], y[end - 1], color="red")
            axes.arrow(x[start + 1],
                       y[start + 1],
                       *self.vehicle_states[0, 2:4],
                       head_width=1.0,
                       width=0.25,
                       color="red")

    def _draw_vehicles(self, axes) -> None:
        """Show nearby vehicles and the ego footprint in the current view."""
        diagonal = np.sqrt(3.4**2 + 2**2)
        for i, vehicle in enumerate(self.other_vehicles):
            x, y, speed = vehicle[:3]
            heading = vehicle[5]
            offset = heading + np.arctan(2 / 3.4)
            corner = (x - diagonal / 2 * np.cos(offset),
                      y - diagonal / 2 * np.sin(offset))
            color = (1.0, 0.647, 0.0) if i < self.obstacle_count else (0, 0.7,
                                                                       0.8)
            axes.add_artist(
                patches.Rectangle(corner,
                                  width=4.0,
                                  height=1.4,
                                  angle=np.degrees(heading),
                                  facecolor=color))
            if (self._window_start + 2.5 < x < self._window_end - 2.5 and
                    -12 < y < 12):
                axes.text(x - 1.5, y - 0.7, str(round(speed, 2)), fontsize=14)

        x, y, speed = self.vehicle_states[0, :3]
        footprint = patches.Ellipse((x, y),
                                    width=_VEHICLE_LENGTH,
                                    height=_VEHICLE_WIDTH,
                                    zorder=10,
                                    alpha=0.7,
                                    facecolor=(1, 102 / 255, 102 / 255))
        axes.add_artist(footprint)
        footprint.set_clip_box(axes.bbox)
        offset = self.ego_heading + np.arctan(1.22 / 3.6)
        corner = (x - diagonal / 2 * np.cos(offset),
                  y - diagonal / 2 * np.sin(offset))
        axes.add_artist(
            patches.Rectangle(corner,
                              width=4.0,
                              height=1.4,
                              angle=np.degrees(self.ego_heading),
                              zorder=10,
                              facecolor=(1, 0.3, 0.1)))
        axes.text(x - 1.5,
                  y - 0.7,
                  str(round(speed, 2)),
                  fontsize=14,
                  zorder=20)

    def _draw_matplotlib_frame(self) -> None:
        """Update the live view before integrating the next control input."""
        self._figure.clear()
        axes = self._figure.add_subplot(111, aspect="equal")
        self._draw_candidate_trajectories(axes)
        self._draw_vehicles(axes)
        axes.plot(self._history_x, self._history_y, color=(1, 0.5, 0.5))
        axes.set_xlabel("Forward travel distance X (m)", fontsize=24)
        axes.set_ylabel("Global Y (m)", fontsize=24)
        plt.xticks(fontproperties="Times New Roman", size=20)
        plt.yticks(fontproperties="Times New Roman", size=20)

        self._window_start = self.vehicle_states[0, 0] - 50
        self._window_end = self.vehicle_states[0, 0] + 130
        axes.fill_between([152, 500], -1.99, -9.375, color="black")
        axes.set_title(f"BPHTO · {self.scenario_name}", fontsize=20)
        for y in (-5.625, 1.875, -1.875, 5.625, -9.375, 9.375):
            axes.plot([self._window_start, self._window_end], [y, y],
                      color="black",
                      linestyle="--",
                      alpha=0.2)
        axes.set_xlim(self._window_start, self._window_end)
        axes.set_ylim(-13.125, 9.375)
        self._figure.tight_layout()
        if self._cycle == 1:
            plt.pause(10)
        plt.pause(1e-20)


def main(args=None):
    """Start the highway simulator and release its ROS resources on shutdown."""
    rclpy.init(args=args)
    simulator = HighwaySimulator("bphto_highway_simulator")
    try:
        rclpy.spin(simulator)
    except (KeyboardInterrupt, executors.ExternalShutdownException):
        pass
    finally:
        simulator.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
