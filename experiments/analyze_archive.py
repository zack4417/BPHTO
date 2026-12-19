#!/usr/bin/env python3
"""Summarize the BPHTO paper logs and optionally plot the recorded trajectories."""

import argparse
from pathlib import Path

from matplotlib.figure import Figure
import numpy as np

_CRUISE_ROWS = 350  # All three archived performance_compare.py scripts.
_CUT_IN_DT = 0.08
_LEAD_CHANGE = 14  # First HV2 sample in vel_comp.py and barrier_recovery_comp.py.
_BLUE = "#14668a"
_ORANGE = "#c95220"
_GREEN = "#158060"


def _read(path, rows, columns):
    """Load the exact window used by the original plot and check cycle order."""
    try:
        data = np.loadtxt(path, max_rows=rows, ndmin=2)
    except (OSError, ValueError) as error:
        raise ValueError(f"Cannot read {path}: {error}") from error
    if data.shape != (rows, columns) or not np.isfinite(data).all():
        raise ValueError(f"{path}: expected {rows} rows of {columns} finite "
                         f"values, got shape {data.shape}")
    # The cut-in safety log counts cycles from 2. State logs start at 1.
    index, start = (5, 2) if columns == 7 else (13, 1)
    if not np.array_equal(data[:, index], np.arange(start, start + rows)):
        raise ValueError(f"{path}: unexpected cycle numbers in column {index}")
    return data


def _timings(archive, trajectories, vehicles):
    """Read the first 300 cycle times in milliseconds, as in optimization_time.py."""
    name = f"PTO{trajectories}_gamma02_obs{vehicles}.txt"
    path = archive / "Disscussion" / name
    times = _read(path, 300, 16)[:, 12] * 1000
    if (times < 0).any():
        raise ValueError(f"{path}: negative cycle time")
    return times


def _summarize(cruise, lanes, safety, sweeps):
    """Print the table metrics that can be recovered from the selected logs."""
    print(
        "Cruise (350 cycles)    Mean speed (m/s)   Mean |jx|   Peak |jx| (m/s³)"
    )
    for label, data in cruise.items():
        jerk = abs(data[:, 10])
        print(f"{label:22} {data[:, 3].mean():15.4f} {jerk.mean():11.4f} "
              f"{jerk.max():11.4f}")
    print("Static IDM uses the archived script's 35 s window. "
          "The paper describes 30 s.")
    changed = np.diff(lanes) != 0
    frequent = np.count_nonzero(changed[1:] & changed[:-1])
    print(f"NGSIM BPHTO consecutive target-lane changes: "
          f"{frequent}/{len(lanes)} ({100 * frequent / len(lanes):.2f}%)")
    print(f"Cut-in over 19.2 s: minimum headway {safety[:, 0].min():.2f} m, "
          f"{(safety[:, 0] < 20).sum()}/{len(safety)} samples below 20 m")
    print("Median cycle times in ms (300 samples per configuration)")
    for label, series in sweeps.items():
        values = ", ".join(
            f"{n} = {np.median(t):.2f}" for n, t in series.items())
        print(f"  {label}: {values}")


def _plot_cruise(output, cruise, lanes):
    """Plot Fig. 2 signals and the BPHTO target-lane series from Fig. 10."""
    fig = Figure(figsize=(9, 7), constrained_layout=True)
    path, angle, jerk = fig.subplots(3, 1)
    fig.suptitle("Dynamic IDM cruise")
    for method, color in (("BPHTO", _BLUE), ("BTO", _ORANGE)):
        data = cruise.get(f"Dynamic IDM · {method}")
        if data is None:
            continue
        time = data[:, 13] * 0.1
        path.plot(data[:, 0], data[:, 1], color=color, label=method)
        angle.plot(time, data[:, 2], color=color)
        jerk.plot(time, data[:, 10], color=color)
    path.set(xlabel="Global x (m)", ylabel="Global y (m)")
    path.legend(ncol=2)
    angle.set(xlabel="Time (s)", ylabel="Heading (rad)")
    jerk.set(xlabel="Time (s)", ylabel="Longitudinal jerk (m/s³)")
    fig.savefig(output / "idm_cruise.png", dpi=150)

    # The original plot stretches 350 samples to 35 s, whereas NGSIM uses 28 s.
    fig = Figure(figsize=(9, 3), constrained_layout=True)
    ax = fig.subplots()
    ax.step(np.arange(1, len(lanes) + 1), lanes, where="post", color=_BLUE)
    ax.set(title="NGSIM cruise · BPHTO",
           xlabel="Planning cycle",
           ylabel="Target lane",
           yticks=range(1, 7),
           ylim=(0.7, 6.3))
    ax.grid(axis="y", alpha=0.25)
    fig.savefig(output / "ngsim_target_lane.png", dpi=150)


def _trajectory(fig, ax, state):
    """Color the recorded ego positions by longitudinal speed."""
    points = ax.scatter(state[:, 0],
                        state[:, 1],
                        c=state[:, 3],
                        cmap="viridis",
                        s=12,
                        linewidths=0)
    fig.colorbar(points, ax=ax, label="Speed (m/s)")
    ax.set(xlabel="Global x (m)", ylabel="Global y (m)")


def _plot_cut_in(output, state, safety):
    """Plot Figs. 5–8 signals without differencing across the lead vehicle swap."""
    fig = Figure(figsize=(11, 8), constrained_layout=True)
    fig.suptitle("NGSIM cut-in · BPHTO")
    grid = fig.add_gridspec(3, 2)
    _trajectory(fig, fig.add_subplot(grid[0, :]), state)
    velocity, accel, jerk, gap = [
        fig.add_subplot(grid[i, j]) for i in (1, 2) for j in (0, 1)
    ]
    time = np.arange(len(safety)) * _CUT_IN_DT
    # Cut-in safety columns 0–2 hold headway, ego speed and lead speed.
    for label, section, color in (("Ego", slice(None), _BLUE),
                                  ("HV1", slice(_LEAD_CHANGE), _ORANGE),
                                  ("HV2", slice(_LEAD_CHANGE, None), _GREEN)):
        t = time[section]
        speed = safety[section, 1 if label == "Ego" else 2]
        velocity.plot(t, speed, color=color, label=label)
        accel.plot(t[:-1], np.diff(speed) / _CUT_IN_DT, color=color)
        if label != "Ego":
            gap.plot(t, safety[section, 0], color=color, label=label)
    jerk.plot(state[:, 13] * _CUT_IN_DT,
              state[:, 10],
              color=_BLUE,
              label="Longitudinal")
    jerk.plot(state[:, 13] * _CUT_IN_DT,
              state[:, 11],
              color=_ORANGE,
              label="Lateral")
    gap.axhline(20, color="0.35", linestyle="--", label="20 m threshold")
    for ax in (velocity, gap, jerk):
        ax.legend(ncol=3, fontsize=9)
    for ax, label in ((velocity, "Speed (m/s)"), (accel, "Acceleration (m/s²)"),
                      (jerk, "Ego jerk (m/s³)"), (gap, "Headway (m)")):
        ax.set(xlabel="Time (s)", ylabel=label, xlim=(0, 19.2))
        ax.axvline(_LEAD_CHANGE * _CUT_IN_DT, color="0.4", linestyle=":")
    fig.savefig(output / "ngsim_cut_in.png", dpi=150)


def _plot_experiments(output, road, sweeps):
    """Plot the road construction run and both computation-time sweeps."""
    fig = Figure(figsize=(9, 3.5), constrained_layout=True)
    ax = fig.subplots()
    _trajectory(fig, ax, road)
    # Section VI-C1 specifies the blocked region in global coordinates.
    ax.fill_between([150, road[-1, 0]], 1.875, 9.375, color="#f6e5cb")
    ax.text(155, 5, "Construction zone")
    ax.set_title("IDM road construction · BPHTO, first 20 s")
    fig.savefig(output / "road_construction.png", dpi=150)

    fig = Figure(figsize=(10, 4), constrained_layout=True)
    fig.suptitle("BPHTO computation time · 300 cycles per configuration")
    axes = fig.subplots(1, 2, sharey=True)
    for ax, (label, series) in zip(axes, sweeps.items()):
        ax.boxplot(list(series.values()), positions=list(series))
        ax.set_xlabel(label)
        ax.grid(axis="y", alpha=0.25)
    axes[0].set_ylabel("Cycle time (ms)")
    fig.savefig(output / "timing_experiment.png", dpi=150)


def _analyze(archive, stats, output):
    """Resolve archive-specific paths and time windows from the original scripts."""
    cruise = {
        "Static IDM · BPHTO":
            _read(archive / "IDM_DATA0_Static/PTO5_static_gamma02.txt",
                  _CRUISE_ROWS, 15),
        "Dynamic IDM · BPHTO":
            _read(archive / "IDM_DATA0_Dynamic/PTO3_gamma02.txt", _CRUISE_ROWS,
                  15),
        "NGSIM · BPHTO":
            _read(archive / "NGSIM_DATA0_CRUISE/cruise_gamma02_ngsim.txt",
                  _CRUISE_ROWS, 16)
    }
    if stats:
        cruise["Dynamic IDM · BTO"] = _read(
            stats / "New/Cruise/No-Time-Budget/BTO_gamma02.txt", _CRUISE_ROWS,
            16)
        cruise["NGSIM · BTO"] = _read(
            stats /
            "New/NGSIM/No-Time-Budget/cruise/BTO_cruise_gamma02_ngsim.txt",
            _CRUISE_ROWS, 16)

    # plot_lane.py assigns six 4 m intervals, starting at [-12, -8).
    lanes = np.digitize(cruise["NGSIM · BPHTO"][:, 15], np.arange(-12, 13, 4))
    if not np.isin(lanes, range(1, 7)).all():
        raise ValueError(
            "NGSIM target outside the archived lane range [-12, 12)")
    road = _read(archive / "IDM_DATA0_Dynamic_Repair/PTO5_repair_gamma05.txt",
                 200, 16)
    cut_in = archive / "NGSIM_DATA0_Cutin"
    state = _read(cut_in / "PTO5_gamma02_ngsim_cutin.txt", 240, 15)
    safety = _read(cut_in / "PTO5_gamma02_safety_cutin.txt", 240, 7)
    sweeps = {
        "Trajectories (5 vehicles)": {
            n: _timings(archive, n, 5) for n in range(2, 7)
        },
        "Vehicles (5 trajectories)": {
            n: _timings(archive, 5, n) for n in range(3, 8)
        }
    }
    _summarize(cruise, lanes, safety, sweeps)
    if output:
        output.mkdir(parents=True, exist_ok=True)
        _plot_cruise(output, cruise, lanes)
        _plot_cut_in(output, state, safety)
        _plot_experiments(output, road, sweeps)
        print(f"Saved five plots in {output}")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Covers available BPHTO traces for Figs. 2–3 and 5–10. "
        "The archive lacks the Batch-MPC comparison logs and static BTO run.")
    parser.add_argument("archive",
                        type=Path,
                        help="root directory of the original experiment logs")
    parser.add_argument(
        "--stats-dir",
        type=Path,
        help="optional statistics directory for dynamic BTO runs")
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="write five PNG plots here (default: summaries only)")
    args = parser.parse_args()
    try:
        _analyze(args.archive, args.stats_dir, args.output_dir)
    except (OSError, ValueError) as error:
        parser.exit(
            1, f"{error}\nCheck the input directories listed in --help.\n")


if __name__ == "__main__":
    main()
