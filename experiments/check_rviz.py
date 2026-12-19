#!/usr/bin/env python3
"""Verify the installed RViz2 publishers with dynamic IDM traffic, without a GUI."""

import argparse
import contextlib
import math
import os
from pathlib import Path
import random
import subprocess
import tempfile
import time

import yaml

import check_scenarios

_SOURCE = Path(__file__).resolve().parents[1] / "ros_ws" / "src"
_NODES = (("bphto", "bphto_planner"), ("bphto_simulator", "highway_simulator"))
_FRAMES = 10


def _configure(directory):
    """Keep all test configs and planner outputs inside a temporary workspace."""
    for package, _ in _NODES:
        config = yaml.safe_load(
            (_SOURCE / package / "config.yaml").read_text(encoding="utf-8"))
        if package == "bphto":
            config["setting"] = "cruise_IDM"
            scenario = config["configuration"]["cruise_IDM"]
            scenario.update(state_log="runs/state",
                            trajectory_log="runs/trajectory",
                            safety_log="runs/safety")
        else:
            config["obstacles"] = "dynamic"
        target = directory / "src" / package / "config.yaml"
        target.parent.mkdir(parents=True)
        target.write_text(yaml.safe_dump(config), encoding="utf-8")
    return scenario["candidate_count"], scenario.get("horizon_steps", 50)


def _check_finite(point):
    if not all(math.isfinite(v) for v in (point.x, point.y, point.z)):
        raise ValueError(f"Non-finite RViz coordinate: {point}")


def _markers(array, active):
    """Apply RViz's namespace/ID update rules and catch stale markers."""
    visible = {}
    seen = set()
    for marker in array:
        key = (marker.ns, marker.id)
        if key in seen:
            raise ValueError(f"Duplicate marker key: {key}")
        seen.add(key)
        if marker.action == marker.DELETE:
            active.discard(key)
            continue
        if marker.action != marker.ADD or marker.header.frame_id != "map":
            raise ValueError(f"Unexpected marker action or frame: {key}")
        _check_finite(marker.pose.position)
        for point in marker.points:
            _check_finite(point)
        visible[key] = marker
    stale = active.difference(visible)
    if stale:
        raise ValueError(f"Missing DELETE for stale markers: {stale}")
    active.update(visible)
    return visible


def _validate(frame, active, goals, horizon):
    """Check one synchronized pair of marker arrays and the matching ego TF."""
    from visualization_msgs.msg import Marker

    scene = _markers(frame["scene"], active["scene"])
    ego = _markers(frame["ego"], active["ego"])
    position = frame["tf"].translation
    _check_finite(position)
    vehicle = ego["ego", 0]
    envelope = ego["envelope", 0]
    if vehicle.type != Marker.CUBE or envelope.type != Marker.CYLINDER:
        raise ValueError("Missing ego vehicle box or envelope")
    if not any(m.ns == "traffic" and m.type == Marker.CUBE
               for m in scene.values()):
        raise ValueError("Missing traffic boxes")

    def distance(a, b):
        return math.hypot(a.x - b.x, a.y - b.y)

    if distance(position, vehicle.pose.position) > 1e-5:
        raise ValueError("Ego vehicle and base_link disagree")
    paths = [m for m in scene.values() if m.ns == "trajectories"]
    if {m.id for m in paths} != set(range(goals)):
        raise ValueError("Unexpected candidate trajectory IDs")
    for path in paths:
        if path.type != Marker.LINE_STRIP or len(path.points) != horizon:
            raise ValueError("Unexpected trajectory type or horizon")
        if distance(path.points[0], position) > 0.01:
            raise ValueError("Trajectory does not start at the ego vehicle")
    selected = max(paths, key=lambda path: path.scale.x)
    goal = scene["selected_goal", 0]
    goal_error = distance(goal.pose.position, selected.points[-1])
    if goal.type != Marker.SPHERE or goal_error > 1e-5:
        raise ValueError("Goal marker does not match the highlighted endpoint")
    return position.x


def _observe(node, processes, goals, horizon):
    """Join asynchronous ROS messages by their shared publication timestamp."""
    import rclpy
    from tf2_msgs.msg import TFMessage
    from visualization_msgs.msg import MarkerArray

    pending = {}
    active = {"scene": set(), "ego": set()}
    positions = []

    def receive(key, items):
        if not items:
            return
        stamp = items[0].header.stamp
        if any(item.header.stamp != stamp for item in items):
            raise ValueError(f"Mixed timestamps in {key} message")
        timestamp = (stamp.sec, stamp.nanosec)
        frame = pending.setdefault(timestamp, {})
        frame[key] = items[0].transform if key == "tf" else items
        if len(frame) == 3:
            positions.append(_validate(frame, active, goals, horizon))
            del pending[timestamp]

    def receive_tf(message):
        for tf in message.transforms:
            if tf.header.frame_id == "map" and tf.child_frame_id == "base_link":
                receive("tf", [tf])

    node.create_subscription(MarkerArray, "/visualization_marker_array",
                             lambda msg: receive("scene", msg.markers), 10)
    node.create_subscription(MarkerArray, "/visualization_marker_ev_array",
                             lambda msg: receive("ego", msg.markers), 10)
    node.create_subscription(TFMessage, "/tf", receive_tf, 10)
    deadline = time.monotonic() + 45
    while len(positions) < _FRAMES:
        if time.monotonic() > deadline or any(
                p.poll() is not None for p in processes):
            raise RuntimeError(
                f"Received only {len(positions)} complete frames")
        rclpy.spin_once(node, timeout_sec=0.25)
    if positions[-1] <= positions[0]:
        raise ValueError("Ego vehicle did not advance")
    print(f"PASS RViz2: {_FRAMES} synchronized frames, {goals} trajectories "
          f"of {horizon} points, map -> base_link")


def _run(directory):
    from ament_index_python.packages import get_package_prefix
    import rclpy

    goals, horizon = _configure(directory)
    os.environ.update(BPHTO_HEADLESS="1",
                      BPHTO_RVIZ="1",
                      BPHTO_RVIZ_WAIT="1",
                      ROS_DOMAIN_ID=str(random.randint(1, 89)),
                      ROS_LOCALHOST_ONLY="1",
                      ROS_LOG_DIR=str(directory / "ros-logs"))
    with contextlib.ExitStack() as stack:
        output = stack.enter_context((directory / "nodes.log").open("wb"))
        processes = []
        for package, name in _NODES:
            executable = Path(
                get_package_prefix(package)) / "lib" / package / name
            process = subprocess.Popen([executable],
                                       cwd=directory,
                                       stdout=output,
                                       stderr=subprocess.STDOUT)
            stack.callback(check_scenarios._stop, process)
            processes.append(process)
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("bphto_rviz_check")
        stack.callback(node.destroy_node)
        _observe(node, processes, goals, horizon)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="bphto-rviz-") as tmp:
        directory = Path(tmp)
        try:
            _run(directory)
        except (ImportError, LookupError, OSError, RuntimeError,
                ValueError) as error:
            log = directory / "nodes.log"
            tail = log.read_text(
                errors="replace")[-1500:] if log.exists() else ""
            parser.exit(1, f"FAIL RViz2: {error}\n{tail}\n")


if __name__ == "__main__":
    main()
