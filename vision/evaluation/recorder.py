"""Collects evaluation data while track.py --push runs, so nothing has to be noted by hand.

Writes to vision/results/:
  runs.csv       one row per push attempt (result, time, replans and why, start poses, detection rates)
  detection.csv  one block per program session: how often each tag was detected, and its position spread
  runs/          a map and a camera picture when the route was planned and when the push ended
Charts from these files: python3 tools/make_charts.py
"""

import csv
import math
import time
from pathlib import Path

import cv2

RUN_FIELDS = ["run", "time", "result", "duration_s", "replans", "replan_reasons", "final_error_mm", "message",
              "robot_x0", "robot_y0", "cube_x0", "cube_y0", "target_x", "target_y", "pocket_x", "pocket_y",
              "det_robot_pct", "det_cube_pct", "det_target_pct", "det_pocket_pct"]
DET_FIELDS = ["session", "tag_id", "name", "frames", "seen", "rate_pct", "std_x_mm", "std_y_mm"]
TRACKED = {4: "robot", 6: "cube", 7: "target", 5: "pocketbot"}


class _Spread:
    """Running mean / standard deviation (Welford)."""

    def __init__(self):
        self.n, self.mx, self.my, self.sx, self.sy = 0, 0.0, 0.0, 0.0, 0.0

    def add(self, x, y):
        self.n += 1
        dx, dy = x - self.mx, y - self.my
        self.mx += dx / self.n
        self.my += dy / self.n
        self.sx += dx * (x - self.mx)
        self.sy += dy * (y - self.my)

    def std(self):
        return (math.sqrt(self.sx / (self.n - 1)), math.sqrt(self.sy / (self.n - 1))) if self.n > 1 else (0.0, 0.0)


class Recorder:
    def __init__(self, root):
        self.root = Path(root)
        (self.root / "runs").mkdir(parents=True, exist_ok=True)
        self.runs_csv = self.root / "runs.csv"
        self.det_csv = self.root / "detection.csv"
        self.session = time.strftime("%Y-%m-%d %H:%M:%S")
        self.frames = 0
        self.seen = {i: 0 for i in TRACKED}
        self.spread = {i: _Spread() for i in TRACKED}
        self.run = None
        self.n_runs = self._count_runs()

    def _count_runs(self):
        if not self.runs_csv.exists():
            return 0
        with open(self.runs_csv, newline="") as f:
            return max(0, sum(1 for _ in f) - 1)

    # ---- every frame: which tags were really detected (not the held ones)
    def frame(self, poses):
        self.frames += 1
        ids = set()
        for p in poses:
            if p.marker_id in TRACKED:
                ids.add(p.marker_id)
                self.spread[p.marker_id].add(p.x_mm, p.y_mm)
        for i in ids:
            self.seen[i] += 1
        if self.run is not None:
            self.run["frames"] += 1
            for i in ids:
                self.run["seen"][i] = self.run["seen"].get(i, 0) + 1

    # ---- one push attempt
    def start_run(self, task):
        self.n_runs += 1
        self.run = {"id": self.n_runs, "t0": time.monotonic(), "frames": 0, "seen": {}, "plan_saved": False}
        print(f"recording run {self.n_runs}")

    @property
    def active(self):
        return self.run is not None

    def _save(self, tag, camera, map_img):
        if camera is None or map_img is None:
            return
        base = self.root / "runs" / f"run_{self.run['id']:03d}_{tag}"
        cv2.imwrite(str(base) + "_camera.jpg", camera, [cv2.IMWRITE_JPEG_QUALITY, 85])
        cv2.imwrite(str(base) + "_map.png", map_img)

    def save_plan(self, task, camera, map_img):
        """Call once the route is planned and drawn: evidence of the planned route."""
        if self.run is not None and not self.run["plan_saved"] and task.state == "APPROACH":
            self.run["plan_saved"] = True
            self._save("plan", camera, map_img)

    def finish_run(self, task, result, message, camera, map_img):
        run = self.run
        if run is None:
            return
        self._save("end", camera, map_img)
        info = task.start_info or {}

        def xy(key):
            v = info.get(key)
            return (f"{v[0]:.0f}", f"{v[1]:.0f}") if v else ("", "")

        def pct(i):
            return f"{100.0 * run['seen'].get(i, 0) / max(run['frames'], 1):.0f}"

        row = {
            "run": run["id"], "time": time.strftime("%Y-%m-%d %H:%M:%S"), "result": result,
            "duration_s": f"{time.monotonic() - run['t0']:.1f}", "replans": task.replans,
            "replan_reasons": ";".join(task.replan_reasons), "message": message,
            "final_error_mm": "" if task.final_error_mm is None else f"{task.final_error_mm:.0f}",
            "robot_x0": xy("robot")[0], "robot_y0": xy("robot")[1], "cube_x0": xy("cube")[0], "cube_y0": xy("cube")[1],
            "target_x": xy("target")[0], "target_y": xy("target")[1], "pocket_x": xy("pocket")[0], "pocket_y": xy("pocket")[1],
            "det_robot_pct": pct(4), "det_cube_pct": pct(6), "det_target_pct": pct(7), "det_pocket_pct": pct(5),
        }
        new = not self.runs_csv.exists()
        with open(self.runs_csv, "a", newline="") as f:
            w = csv.DictWriter(f, RUN_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        print(f"run {run['id']} saved to {self.runs_csv}")
        self.run = None

    # ---- end of the program
    def close(self):
        if self.frames < 100:
            return
        new = not self.det_csv.exists()
        with open(self.det_csv, "a", newline="") as f:
            w = csv.DictWriter(f, DET_FIELDS)
            if new:
                w.writeheader()
            for i, name in TRACKED.items():
                sx, sy = self.spread[i].std()
                w.writerow({"session": self.session, "tag_id": i, "name": name, "frames": self.frames,
                            "seen": self.seen[i], "rate_pct": f"{100.0 * self.seen[i] / self.frames:.1f}",
                            "std_x_mm": f"{sx:.1f}", "std_y_mm": f"{sy:.1f}"})
