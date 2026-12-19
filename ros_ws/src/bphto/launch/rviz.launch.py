"""Launch the BPHTO planner, highway simulator and a tracking RViz2 view."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import Shutdown
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _share(package):
    return Path(get_package_share_directory(package))


def _start_demo(context):
    """Use a private working directory so launch never overwrites prior runs."""
    scenario = LaunchConfiguration("scenario").perform(context)
    traffic = LaunchConfiguration("traffic").perform(context)
    if traffic == "static" and scenario != "cruise_IDM":
        raise ValueError("Stationary traffic requires scenario:=cruise_IDM")

    directory = Path(launch_config.log_dir).resolve() / "bphto"
    for package in ("bphto", "bphto_simulator"):
        source = _share(package) / "config.yaml"
        settings = yaml.safe_load(source.read_text(encoding="utf-8"))
        if package == "bphto":
            settings["setting"] = scenario
        else:
            settings["obstacles"] = traffic
        target = directory / "src" / package / "config.yaml"
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(yaml.safe_dump(settings, sort_keys=False),
                          encoding="utf-8")

    simulator_env = {"BPHTO_RVIZ": "1", "BPHTO_RVIZ_WAIT": "1"}
    if scenario.endswith("_NGSIM"):
        data = Path(
            os.environ.get(
                "BPHTO_NGSIM_DIR",
                "src/bphto_simulator/bphto_simulator")).expanduser().resolve()
        filename = "ngsim_data0.csv" if scenario == "cruise_NGSIM" else "ngsim_data1.csv"
        if not (data / filename).is_file():
            raise FileNotFoundError(
                f"Set BPHTO_NGSIM_DIR to the directory containing {filename}.")
        simulator_env["BPHTO_NGSIM_DIR"] = str(data)

    display = _share("bphto") / "rviz" / "highway.rviz"
    return [
        LogInfo(msg=f"BPHTO run directory: {directory}"),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d",
                       str(display), "-t", f"BPHTO - {scenario} - RViz2"],
            on_exit=Shutdown()),
        Node(package="bphto",
             executable="bphto_planner",
             cwd=str(directory),
             output="log",
             on_exit=Shutdown()),
        Node(package="bphto_simulator",
             executable="highway_simulator",
             cwd=str(directory),
             additional_env=simulator_env,
             on_exit=Shutdown()),
    ]


def generate_launch_description():
    """Expose scenario presets without modifying the installed YAML files."""
    planner = yaml.safe_load(
        (_share("bphto") / "config.yaml").read_text(encoding="utf-8"))
    return LaunchDescription([
        DeclareLaunchArgument("scenario",
                              default_value=planner["setting"],
                              choices=list(planner["configuration"]),
                              description="BPHTO driving scenario"),
        DeclareLaunchArgument(
            "traffic",
            default_value="dynamic",
            choices=["dynamic", "static"],
            description="Use static for stationary IDM obstacles"),
        OpaqueFunction(function=_start_demo),
    ])
