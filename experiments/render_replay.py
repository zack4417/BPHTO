#!/usr/bin/env python3
"""Render one or more recorded BPHTO runs as a silent, real-time MP4."""

import argparse
import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import cairo
import yaml

_WIDTH, _HEIGHT = 1440, 810
_INK = "0c1927"
_WHITE = "f0f6fc"
_MUTED = "acbfd1"
_GOLD = "ffca58"
_MINT = "51f3cb"
_BLUE = "80baff"
_RED = "ff776b"
_TITLES = {
    "cruise_IDM": "IDM  /  Dynamic traffic",
    "merge_IDM": "IDM  /  Merge",
    "Racing_IDM": "IDM  /  High speed",
    "cruise_NGSIM": "NGSIM  /  I-80 cruise",
    "Racing_NGSIM": "NGSIM  /  I-80 high speed",
}


def _rows(path):
    return [
        list(map(float, line.split()))
        for line in path.read_text().splitlines()
    ]


class _Run:
    """Align the telemetry logs with the simulator states by planning cycle."""

    def __init__(self, directory):
        config = directory / "src/bphto/config.yaml"
        highway = directory / "src/bphto_simulator/config.yaml"
        # Replay recordings made before the ROS package rename as well.
        if not config.exists():
            config = directory / "src/mpc_car_batch/config.yaml"
            highway = directory / "src/highway_car/config.yaml"
        planner = yaml.safe_load(config.read_text())
        name = planner["setting"]
        params = planner["configuration"][name]
        self.dt = float(params.get("time_step", 0.1))
        self.target = params.get("target_speed", params.get("v_g"))
        self.title = _TITLES[name]
        if yaml.safe_load(highway.read_text())["obstacles"] == "static":
            self.title = "IDM  /  Stationary obstacles"
        self.ngsim = name.endswith("_NGSIM")
        self.frames = [
            json.loads(line)
            for line in (directory / "frames.jsonl").read_text().splitlines()
        ]
        state = _rows(directory / "state.txt")
        safety = _rows(directory / "safety.txt")
        self.count = len(state)
        if not (self.count and len(self.frames) == self.count == len(safety)):
            raise ValueError(f"Incomplete recording in {directory}")
        for i, frame in enumerate(self.frames):
            if (state[i][13] != i + 1 or safety[i][5] != i + 2 or
                    state[i][14] != frame["selected"] or
                    not math.isclose(frame["time"], (i + 1) * self.dt)):
                raise ValueError(
                    f"Mismatched logs at cycle {i+1} in {directory}")
        self.speed = [row[3] for row in state]
        self.cpu = [row[12] * 1000 for row in state]
        self.h = [min(row[:5]) for row in safety]
        self.events = [i for i, f in enumerate(self.frames) if f["overlap"]]
        self.history = [f["ego"][:2] for f in self.frames]
        reach = max(plan[-1][0] - f["ego"][0]
                    for f in self.frames
                    for plan in f["plans"])
        self.scale = min(11.2 if self.ngsim else 12.5, 1080 / max(1, reach + 2))


class _View:
    """Draw a tracking view with equal longitudinal and lateral scales."""

    def __init__(self):
        self.image = cairo.ImageSurface(cairo.FORMAT_RGB24, _WIDTH, _HEIGHT)
        self.ctx = cairo.Context(self.image)
        self.ctx.set_line_cap(cairo.LINE_CAP_ROUND)
        self.ctx.set_line_join(cairo.LINE_JOIN_ROUND)

    def _color(self, color, alpha=1):
        self.ctx.set_source_rgba(*(v / 255 for v in bytes.fromhex(color)),
                                 alpha)

    def _box(self, x, y, w, h, color, radius=0, alpha=1):
        c = self.ctx
        if radius:
            for corner, (cx, cy) in enumerate(
                ((x + w - radius, y + radius), (x + w - radius, y + h - radius),
                 (x + radius, y + h - radius), (x + radius, y + radius))):
                c.arc(cx, cy, radius, (corner - 1) * math.pi / 2,
                      corner * math.pi / 2)
            c.close_path()
        else:
            c.rectangle(x, y, w, h)
        self._color(color, alpha)
        c.fill()

    def _dot(self, x, y, r, color):
        self.ctx.arc(x, y, r, 0, 2 * math.pi)
        self._color(color)
        self.ctx.fill()

    def _line(self, points, color, width=2, alpha=1, dash=()):
        c = self.ctx
        for x, y in points:
            c.line_to(x, y)
        self._color(color, alpha)
        c.set_line_width(width)
        c.set_dash(dash)
        c.stroke()
        c.set_dash(())

    def _text(self, x, y, value, size, color=_WHITE, bold=False, right=False):
        c = self.ctx
        c.select_font_face(
            "DejaVu Sans", cairo.FONT_SLANT_NORMAL,
            cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
        c.set_font_size(size)
        if right:
            x -= c.text_extents(value).x_advance
        c.move_to(x, y)
        self._color(color)
        c.show_text(value)
        c.new_path()

    def _car(self, x, y, angle, scale, color, ego=False):
        c = self.ctx
        c.save()
        c.translate(x, y)
        c.rotate(-angle)
        c.scale(scale, scale)
        self._box(-2.4, -0.83, 4.82, 2.06, "030e1d", 0.43, 0.65)
        self._box(-2.25, -0.94, 4.5, 1.88, color, 0.4)
        self._box(-1.58, -0.81, 2.95, 1.62, "1a3148", 0.33)
        self._box(-1.02, -0.67, 1.6, 1.34, color, 0.17)
        self._line([(0.98, -0.6), (1.18, 0), (0.98, 0.6)], "7398b1", 0.12, 0.84)
        self._line([(-1.83, -0.82), (1.65, -0.82)], _WHITE, 0.09, 0.8)
        for sign in [-1, 1]:
            self._box(1.96, sign * 0.53 - 0.16, 0.18, 0.32, _WHITE, 0.07)
            self._box(-2.2, sign * 0.54 - 0.17, 0.16, 0.34, "fb7760", 0.06)
        if ego:
            self._line([(-0.42, -0.35), (-0.04, 0), (-0.42, 0.35)], _INK, 0.17)
        c.restore()

    def _header(self, run, i):
        for offset, color in ((-16, _BLUE), (0, _MINT), (16, _BLUE)):
            self._line([(48 + 56 * t / 24, 54 + offset *
                         (1 - math.cos(math.pi * t / 24)) / 2)
                        for t in range(25)], color, 4)
        self._text(124, 66, "BPHTO", 34, _WHITE, True)
        self._line([(283, 34), (283, 73)], "395067", 2)
        self._text(310, 65, run.title, 33, _WHITE, True)
        self._text(1392, 50,
                   f"{run.frames[i]['time']:.2f} / {run.count * run.dt:.2f} s",
                   26, _WHITE, True, True)
        self._text(1392,
                   80,
                   f"Cycle {i+1} of {run.count}",
                   19,
                   _MUTED,
                   right=True)
        self._box(49, 112, 30, 14, _GOLD, 5)
        self._text(90, 126, "Ego", 20)
        self._box(166, 112, 30, 14, "bfcede", 5)
        self._text(206, 126, "Traffic", 20)
        self._line([(310, 119), (354, 119)], _MINT, 5)
        self._text(366, 126, "Selected plan", 20)
        self._line([(543, 119), (590, 119)], _BLUE, 3, dash=(7, 6))
        self._text(601, 126, "Alternatives", 20)
        self._line([(763, 119), (807, 119)], _GOLD, 4)
        self._text(820, 126, "Ego history", 20)
        count = len(run.events)
        self._text(1392, 126, f"Buffer flags   {count} / {run.count} cycles",
                   20, _RED if count else _MUTED, bool(count), True)

    def _road(self, run, i):
        frame = run.frames[i]
        ego = frame["ego"]
        scale = run.scale
        mid_y = 1.4 if run.ngsim else -1.875

        def project(x, y):
            return (291 + (x - ego[0]) * scale, 329 - (y - mid_y) * scale)

        c = self.ctx
        c.save()
        c.rectangle(48, 155, 1344, 345)
        c.clip()
        self._box(48, 155, 1344, 345, "172c3c")
        if run.ngsim:
            # The I-80 logs provide vehicle states, not surveyed lane boundaries.
            for y in range(-12, 16, 4):
                py = project(0, y)[1]
                self._line([(48, py), (1392, py)], "8aa5bf", 1.5, 0.3, (3, 6))
        else:
            top, bottom = project(0, 9.375)[1], project(0, -13.125)[1]
            self._box(48, top, 1344, bottom - top, "243749")
            for n in range(7):
                py = top + n * 3.75 * scale
                if n in (0, 6):
                    self._line([(48, py), (1392, py)], "a5bbca", 2.5, 0.75)
                else:
                    start = project(math.floor(ego[0] / 9) * 9 - 36, 0)[0]
                    self._line([(start, py), (1392, py)], "a1bbd0", 2, 0.45,
                               (3 * scale, 6 * scale))
        for x in range(int(ego[0] // 20) * 20 - 40, int(ego[0]) + 160, 20):
            px = project(x, 0)[0]
            self._line([(px, 155), (px, 500)], "8caec8", 1, 0.17)
        self._line([project(*point) for point in run.history[:i + 1]], _GOLD, 4,
                   0.92)
        for j, plan in enumerate(frame["plans"]):
            if j != frame["selected"]:
                path = [project(*p) for p in plan]
                self._line(path, _BLUE, 3.1, 0.86, (8, 8))
                self._dot(*path[-1], 4.5, _BLUE)
        plan = frame["plans"][frame["selected"]]
        path = [project(*point) for point in plan]
        self._line(path, "0c3642", 9)
        self._line(path, _MINT, 4.8)
        self._dot(*path[-1], 8, _MINT)
        self._dot(*path[-1], 4, _INK)
        for vehicle in frame["traffic"]:
            x, y = project(*vehicle[:2])
            if 10 <= x <= 1430:
                self._car(x, y, vehicle[4], scale, "bfcede")
        px, py = project(*ego[:2])
        self._car(px, py, ego[4], scale, _GOLD, True)
        if frame["overlap"]:
            c.arc(px, py, 43, 0, 2 * math.pi)
            self._color(_RED)
            c.set_line_width(5)
            c.stroke()
            self._box(64, 170, 250, 42, _RED, 8)
            self._text(79, 198, "BUFFER OVERLAP", 22, _INK, True)
        c.restore()
        for x in range(int(ego[0] // 20) * 20 - 40, int(ego[0]) + 160, 20):
            px = project(x, 0)[0]
            if 78 < px < 1363:
                self._line([(px, 500), (px, 508)], "7793a9", 2)
                self._text(px - 16, 531, f"{x} m", 17, _MUTED)

    def _metric(self, x, name, unit, values, i, color, caption):
        self._box(x, 556, 434, 158, "162a3d", 13)
        self._text(x + 21, 590, name, 20, _MUTED, True)
        self._text(x + 21, 647, f"{values[i]:.2f}", 42, color, True)
        self._text(x + 21, 689, caption, 18, _MUTED)
        self._text(x + 411, 590, unit, 19, _MUTED, right=True)
        # Show the complete run in the background, with the elapsed trace on top.
        low, high = min(values), max(values)
        spread = max(high - low, 1e-6)
        step = 163 / max(1, len(values) - 1)
        points = [(x + 245 + step * k, 671 - 49 * (v - low) / spread)
                  for k, v in enumerate(values)]
        self._line(points, "526779", 2.5)
        self._line(points[:i + 1], color, 2.5)
        self._dot(*points[i], 5, color)

    def draw(self, run, i):
        self._box(0, 0, _WIDTH, _HEIGHT, _INK)
        self._header(run, i)
        self._road(run, i)
        self._metric(48, "Speed command", "m/s", run.speed, i, _GOLD,
                     f"Target  {run.target:g} m/s")
        self._metric(503, "Solver CPU time", "ms", run.cpu, i, _BLUE,
                     f"Mean  {sum(run.cpu)/run.count:.2f} ms")
        self._metric(958, "Minimum logged h", "unitless", run.h, i,
                     _RED if run.h[i] < 0 else _MINT,
                     f"Run min  {min(run.h):.2f}")
        self._box(48, 744, 1344, 5, "375066", 2)
        self._box(48, 744, 1344 * (i + 1) / run.count, 5, _MINT)
        for event in run.events:
            self._box(48 + 1344 * event / run.count, 741, 1344 / run.count, 11,
                      _RED)
        guides = "Dotted lines mark 4 m grid intervals" if run.ngsim else "Lane spacing 3.75 m"
        self._text(48, 783, guides + "   ·   Vehicle symbols are schematic", 18,
                   _MUTED)
        candidates = len(run.frames[i]["plans"])
        self._text(
            1392,
            783,
            f"Simulation step  {run.dt*1000:g} ms    /    {candidates} candidates",
            18,
            _MUTED,
            right=True)
        self.image.flush()
        return self.image.get_data()


def _render(run, output, ffmpeg):
    view = _View()
    command = [
        ffmpeg, "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgra",
        "-s", f"{_WIDTH}x{_HEIGHT}", "-r",
        str(1 / run.dt), "-i", "-", "-vf", "fps=50", "-c:v", "libx264", "-crf",
        "18", "-threads", "4", "-preset", "veryfast", "-pix_fmt", "yuv420p",
        "-an",
        str(output)
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        try:
            for i in range(run.count):
                encoder.stdin.write(view.draw(run, i))
        finally:
            encoder.stdin.close()
    if encoder.returncode:
        raise RuntimeError(f"FFmpeg exited with code {encoder.returncode}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs",
                        type=Path,
                        nargs="+",
                        help="Directories created with --record")
    parser.add_argument("--output",
                        type=Path,
                        required=True,
                        help="New MP4 path")
    parser.add_argument("--ffmpeg", default="ffmpeg", help="FFmpeg executable")
    args = parser.parse_args()
    if args.output.exists() or args.output.suffix.lower() != ".mp4":
        parser.error("Choose a new .mp4 file.")
    try:
        with TemporaryDirectory() as temp:
            files = []
            for i, directory in enumerate(args.runs):
                run = _Run(directory)
                print(f"{run.title} · {run.count} cycles", flush=True)
                part = Path(temp) / f"{i}.mp4"
                _render(run, part, args.ffmpeg)
                files.append(f"file '{part.name}'\n")
            manifest = Path(temp) / "files.txt"
            manifest.write_text("".join(files))
            subprocess.run([
                args.ffmpeg, "-loglevel", "error", "-n", "-f", "concat", "-i",
                str(manifest), "-c", "copy", "-movflags", "+faststart",
                str(args.output)
            ],
                           check=True)
    except (OSError, RuntimeError, ValueError,
            subprocess.CalledProcessError) as error:
        parser.exit(1, f"Replay failed: {error}\n")


if __name__ == "__main__":
    main()
