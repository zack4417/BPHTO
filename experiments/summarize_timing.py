#!/usr/bin/env python3
"""Summarize the archived IDM obstacle-count timing experiment."""

import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

SAMPLE_COUNT = 1000
TIME_COLUMN = 15  # Zero-based index, as in the original optimization_time.py.


def read_sample_ms(path: Path) -> list[float]:
    sample = []
    with path.open(encoding="utf-8") as log:
        for line_number, line in enumerate(log, start=1):
            fields = line.split("#", 1)[0].split()
            if not fields:
                continue
            try:
                milliseconds = float(fields[TIME_COLUMN]) * 1000
                if not math.isfinite(milliseconds) or milliseconds < 0:
                    raise ValueError
            except (IndexError, ValueError) as error:
                raise ValueError(
                    f"{path}:{line_number}: invalid timing value") from error
            sample.append(milliseconds)
            if len(sample) == SAMPLE_COUNT:
                break

    if len(sample) != SAMPLE_COUNT:
        raise ValueError(
            f"{path}: expected {SAMPLE_COUNT} samples, found {len(sample)}")
    return sample


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "archive",
        type=Path,
        help="Root directory of the obstacle-count timing logs.")
    args = parser.parse_args()

    summaries = []
    try:
        for obstacle_count in range(3, 7):
            log_path = args.archive / "Disscussion" / f"IDM_cruise_com_3tree_{obstacle_count}obs.txt"
            sample = read_sample_ms(log_path)
            summaries.append((
                obstacle_count,
                len(sample),
                f"{min(sample):.6f}",
                f"{statistics.mean(sample):.6f}",
                f"{max(sample):.6f}",
            ))
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")

    output = csv.writer(sys.stdout, lineterminator="\n")
    output.writerow(["obstacles", "samples", "min_ms", "mean_ms", "max_ms"])
    output.writerows(summaries)


if __name__ == "__main__":
    main()
