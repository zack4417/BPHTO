#!/usr/bin/env python3
"""Run a bounded BPHTO experiment and keep its logs in a new directory."""

import argparse
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import time

import numpy as np
import yaml

_SOURCE = Path(__file__).resolve().parents[1] / "ros_ws" / "src"


def _read_config(package):
    return yaml.safe_load(
        (_SOURCE / package / "config.yaml").read_text(encoding="utf-8"))


def _configure(args, config):
    """Make the run self-contained without rewriting the checkout's YAML."""
    config["setting"] = args.scenario
    scenario = config["configuration"][args.scenario]
    scenario.update(state_log="state.txt",
                    trajectory_log="trajectory.txt",
                    safety_log="safety.txt")
    highway = _read_config("bphto_simulator")
    highway["obstacles"] = "static" if args.static else "dynamic"
    args.output.mkdir(parents=True, exist_ok=False)
    configs = {"bphto": config, "bphto_simulator": highway}
    for package, settings in configs.items():
        path = args.output / "src" / package / "config.yaml"
        path.parent.mkdir(parents=True)
        path.write_text(yaml.safe_dump(settings, sort_keys=False),
                        encoding="utf-8")
    return scenario.get("horizon_steps", 50)


def _run(args, executable):
    """Pair each published simulator state with the responding trajectory batch."""
    import rclpy
    from bphto_simulator import highway_simulator

    class RecordingSimulator(highway_simulator.HighwaySimulator):
        """Observe the normal simulator callbacks without changing dynamics."""

        cycles = 0
        minimum_distance = float("inf")

        def __init__(self):
            super().__init__("bphto_highway_simulator")
            self.overlaps = []

        def _publish_vehicle_states(self):
            delta = self.other_vehicles[:, :2] - self.vehicle_states[0, :2]
            distance = np.hypot(delta[:, 0], delta[:, 1]).min()
            self.minimum_distance = min(self.minimum_distance, float(distance))
            if args.record:
                # Save traffic before the simulator recycles remote vehicles.
                self._frame = {
                    "ego": [*self.vehicle_states[0], self.ego_heading],
                    "traffic": self.other_vehicles[:, [0, 1, 2, 3, 5]].tolist(),
                    "time": self._cycle * self.time_step,
                    "overlap": bool(self.buffer_overlap),
                }
            super()._publish_vehicle_states()

        def _on_trajectory_command(self, command):
            super()._on_trajectory_command(command)
            self.cycles += 1
            if self.buffer_overlap:
                self.overlaps.append(self.cycles)
            if args.record:
                xy = [[p.position.x, p.position.y] for p in command.batch.poses]
                self._frame["plans"] = np.reshape(
                    xy, (command.goals, -1, 2)).tolist()
                self._frame["selected"] = command.index
                with open("frames.jsonl", "a", encoding="utf-8") as stream:
                    print(json.dumps(self._frame, allow_nan=False), file=stream)

    simulator = None
    try:
        with open("planner.log", "w", encoding="utf-8") as log:
            planner = subprocess.Popen([executable],
                                       stdout=log,
                                       stderr=subprocess.STDOUT)
            try:
                # Start the simulator after the planner opens its run logs.
                deadline = time.monotonic() + 15
                while not Path("state.txt").exists():
                    timed_out = time.monotonic() > deadline
                    if planner.poll() is not None or timed_out:
                        raise RuntimeError(
                            "Planner startup failed. See planner.log.")
                    time.sleep(0.05)
                rclpy.init(args=[])
                simulator = RecordingSimulator()
                last_update = time.monotonic()
                while simulator.cycles < args.steps:
                    if planner.poll() is not None:
                        raise RuntimeError("Planner exited. See planner.log.")
                    before = simulator.cycles
                    rclpy.spin_once(simulator, timeout_sec=0.5)
                    if simulator.cycles != before:
                        last_update = time.monotonic()
                    elif time.monotonic() - last_update > 10:
                        raise RuntimeError(
                            f"Stopped at {before}/{args.steps} cycles. "
                            "Check the scenario endpoint and planner.log.")
            finally:
                if planner.poll() is None:
                    planner.send_signal(signal.SIGINT)
                    try:
                        planner.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        planner.kill()
                        planner.wait()
    finally:
        if simulator is not None:
            simulator.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    return simulator.overlaps, simulator.minimum_distance


def _summarize(steps, horizon, overlaps, minimum_distance):
    """Report the planner's CPU clock and the simulator's separate diagnostics."""
    state = np.loadtxt("state.txt", ndmin=2)
    safety = np.loadtxt("safety.txt", ndmin=2)
    trajectory = np.loadtxt("trajectory.txt", ndmin=2)
    for values, shape in ((state, (steps, 16)), (safety, (steps, 7)),
                          (trajectory, (steps * horizon, 7))):
        if values.shape != shape or not np.isfinite(values).all():
            raise ValueError(f"Expected finite log data with shape {shape}.")
    cycles = np.arange(1, steps + 1)
    if not (np.array_equal(state[:, 13], cycles) and
            np.array_equal(safety[:, 5], cycles + 1)):
        raise ValueError("Unexpected state or safety cycle numbers.")
    # Sample 1 of each logged plan supplies the next speed, acceleration and jerk.
    if not np.array_equal(trajectory[1::horizon, 2:], state[:,
                                                            [3, 8, 9, 10, 11]]):
        raise ValueError("Selected trajectory and command logs disagree.")
    cpu_ms = 1000 * state[:, 12]
    margin = safety[:, :5].min(axis=1)
    summary = {
        "cycles": steps,
        "mean_command_mps": float(state[:, 3].mean()),
        "mean_abs_longitudinal_jerk_mps3": float(np.abs(state[:, 10]).mean()),
        "mean_solver_cpu_ms": float(cpu_ms.mean()),
        "p95_solver_cpu_ms": float(np.percentile(cpu_ms, 95)),
        "minimum_logged_h": float(margin.min()),
        "cycles_with_negative_h": int((margin < 0).sum()),
        "simulator_overlap_cycles": len(overlaps),
        "overlap_cycle_numbers": overlaps,
        "minimum_center_distance_m": minimum_distance,
    }
    report = json.dumps(summary, indent=2)
    Path("summary.json").write_text(report + "\n", encoding="utf-8")
    print(report)


def main():
    config = _read_config("bphto")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=config["configuration"])
    parser.add_argument("--output",
                        type=Path,
                        required=True,
                        help="New directory for configs, logs and summary")
    parser.add_argument("--steps",
                        type=int,
                        help="Default 100, or 25 for merge")
    parser.add_argument("--static",
                        action="store_true",
                        help="Use stationary traffic with cruise_IDM")
    parser.add_argument("--ngsim-dir",
                        type=Path,
                        help="Processed I-80 CSV folder")
    parser.add_argument(
        "--record",
        action="store_true",
        help="Also write traffic and all candidates to frames.jsonl")
    args = parser.parse_args()
    if args.steps is None:
        args.steps = 25 if args.scenario == "merge_IDM" else 100
    if args.steps < 1 or (args.static and args.scenario != "cruise_IDM"):
        parser.error("Use positive steps and reserve --static for cruise_IDM.")
    if args.scenario.endswith("_NGSIM"):
        folder = args.ngsim_dir or Path(
            os.getenv("BPHTO_NGSIM_DIR",
                      _SOURCE / "bphto_simulator" / "bphto_simulator"))
        recording = 0 if args.scenario == "cruise_NGSIM" else 1
        name = f"ngsim_data{recording}.csv"
        if not (folder / name).is_file():
            parser.error(f"Missing {folder / name}. Set --ngsim-dir.")
        os.environ["BPHTO_NGSIM_DIR"] = str(folder.resolve())

    try:
        from ament_index_python import packages
        prefix = Path(packages.get_package_prefix("bphto"))
        executable = prefix / "lib" / "bphto" / "bphto_planner"
        horizon = _configure(args, config)
        os.environ.update(BPHTO_HEADLESS="1",
                          BPHTO_RVIZ="0",
                          ROS_LOCALHOST_ONLY="1",
                          ROS_DOMAIN_ID=str(random.randint(1, 89)),
                          ROS_LOG_DIR=str(args.output.resolve() / "ros-logs"))
        os.chdir(args.output)
        overlaps, minimum_distance = _run(args, executable)
        _summarize(args.steps, horizon, overlaps, minimum_distance)
    except (ImportError, OSError, LookupError, RuntimeError,
            ValueError) as error:
        parser.exit(1, f"{args.scenario}: {error}\n")


if __name__ == "__main__":
    main()
