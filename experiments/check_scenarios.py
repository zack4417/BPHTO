#!/usr/bin/env python3
"""Run headless BPHTO scenarios after sourcing the built ROS 2 workspace."""

import argparse
import contextlib
import math
import os
from pathlib import Path
import random
import signal
import subprocess
import tempfile
import time

import yaml

_SOURCE = Path(__file__).resolve().parents[1] / "ros_ws" / "src"
_NODES = (("bphto", "bphto_planner"), ("bphto_simulator", "highway_simulator"))


def _stop(process):
    """Stop the ROS node and reap it even if graceful shutdown stalls."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def _validate(path, width):
    """Check the log schema and return its number of complete numeric rows."""
    row = 0
    with path.open(encoding="utf-8") as log:
        for row, line in enumerate(log, 1):
            fields = line.split()
            if len(fields) != width or not all(
                    math.isfinite(float(value)) for value in fields):
                raise ValueError(f"Invalid {path.name} row {row}")
    return row


def _check(directory, scenario, obstacles, domain, ngsim_dir):
    """Run one isolated planner and simulator pair using temporary configs."""
    from ament_index_python.packages import get_package_prefix

    steps = 25 if scenario == "merge_IDM" else 100
    horizon = 60 if scenario.endswith("_NGSIM") else 50
    env = dict(os.environ,
               BPHTO_HEADLESS="1",
               BPHTO_RVIZ="0",
               ROS_DOMAIN_ID=str(domain),
               ROS_LOCALHOST_ONLY="1",
               ROS_LOG_DIR=str(directory / "ros-logs"))
    if ngsim_dir:
        env["BPHTO_NGSIM_DIR"] = str(ngsim_dir.resolve())

    for package, _ in _NODES:
        source = _SOURCE / package / "config.yaml"
        config = yaml.safe_load(source.read_text(encoding="utf-8"))
        if package == "bphto":
            config["setting"] = scenario
            params = config["configuration"][scenario]
            params.update(state_log="runs/state",
                          trajectory_log="runs/trajectory",
                          safety_log="runs/safety")
            if params.get("horizon_steps", 50) != horizon:
                raise ValueError(f"Expected {horizon} horizon steps")
        else:
            config["obstacles"] = obstacles
        target = directory / "src" / package / "config.yaml"
        target.parent.mkdir(parents=True)
        target.write_text(yaml.safe_dump(config), encoding="utf-8")

    trajectory = directory / "runs/trajectory"
    with contextlib.ExitStack() as stack:
        output = stack.enter_context((directory / "nodes.log").open("wb"))
        nodes = []
        for package, name in _NODES:
            executable = Path(
                get_package_prefix(package)) / "lib" / package / name
            node = subprocess.Popen([executable],
                                    cwd=directory,
                                    env=env,
                                    stdout=output,
                                    stderr=subprocess.STDOUT)
            stack.callback(_stop, node)
            nodes.append(node)
        deadline = time.monotonic() + 90
        while all(node.poll() is None
                  for node in nodes) and time.monotonic() < deadline:
            if trajectory.exists() and trajectory.read_bytes().count(
                    b"\n") >= steps * horizon:
                break
            time.sleep(0.25)
        else:
            tail = (directory / "nodes.log").read_text(errors="replace")[-2000:]
            raise RuntimeError(f"Node exited or timed out.\n{tail}")

    states = _validate(directory / "runs/state", 16)
    safety = _validate(directory / "runs/safety", 7)
    points = _validate(trajectory, 7)
    if states < steps or safety != states or points != states * horizon:
        raise ValueError(f"Inconsistent logs: {states=}, {safety=}, {points=}")
    print(f"PASS {scenario} ({obstacles}): {steps} cycles, horizon {horizon}",
          flush=True)


def main():
    """Run the four synthetic cases and optionally both NGSIM recordings."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ngsim-dir",
        type=Path,
        help="Directory containing ngsim_data0.csv and ngsim_data1.csv")
    args = parser.parse_args()
    cases = [("cruise_IDM", "dynamic"), ("cruise_IDM", "static"),
             ("Racing_IDM", "dynamic"), ("merge_IDM", "dynamic")]
    if args.ngsim_dir:
        for name in ("ngsim_data0.csv", "ngsim_data1.csv"):
            if not (args.ngsim_dir / name).is_file():
                parser.error(f"Missing {args.ngsim_dir / name}")
        cases.extend([("cruise_NGSIM", "dynamic"), ("Racing_NGSIM", "dynamic")])
    domains = random.sample(range(1, 90), len(cases))
    for (scenario, obstacles), domain in zip(cases, domains):
        try:
            with tempfile.TemporaryDirectory(prefix="bphto-") as temporary:
                _check(Path(temporary), scenario, obstacles, domain,
                       args.ngsim_dir)
        except (ImportError, LookupError, OSError, ValueError,
                RuntimeError) as error:
            parser.exit(1, f"FAIL {scenario} ({obstacles}): {error}\n")


if __name__ == "__main__":
    main()
