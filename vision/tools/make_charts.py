"""Charts and a summary for the report, from the data that track.py --push collects.

  python3 vision/tools/make_charts.py                  # reads vision/results/, writes vision/results/charts/
  python3 vision/tools/make_charts.py --results DIR
"""

import argparse
import csv
import sys
from collections import Counter
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception.workspace import VISION_DIR, load_config

OK, BAD, INK, GRID = "#2a6fb0", "#d9622b", "#222222", "#dddddd"     # success blue, failure orange (colour-blind safe pair)
EDGE_MM = 100.0          # a cube closer than this to a wall counts as "edge", to two walls as "corner"


def read(path):
    if not Path(path).exists():
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def num(v):
    return float(v) if v not in ("", None) else None


def scenario(r, W, H):
    x, y = num(r["cube_x0"]), num(r["cube_y0"])
    if x is None:
        return "no plan"
    near = (x < EDGE_MM) + (x > W - EDGE_MM) + (y < EDGE_MM) + (y > H - EDGE_MM)
    base = "corner" if near >= 2 else "edge" if near == 1 else "centre"
    return base + (" + Pocketbot" if r["pocket_x"] != "" else "")


def style(ax, title, xlabel=None, ylabel=None):
    ax.set_title(title, loc="left", fontsize=12, color=INK)
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    if xlabel:
        ax.set_xlabel(xlabel, color=INK)
    if ylabel:
        ax.set_ylabel(ylabel, color=INK)


def reason_key(text):
    """'robot is 126 mm off the push line' -> 'robot off the push line' so equal causes are counted together."""
    t = text.lower()
    for key, name in [("pocketbot moved", "Pocketbot moved"), ("cube moved", "cube moved"), ("off the push line", "robot off the push line"),
                      ("passed the cube", "robot passed the cube"), ("far from the cube", "robot far from the cube"),
                      ("align timed out", "alignment timed out"), ("approach timed out", "approach timed out"),
                      ("heading", "heading off the push line")]:
        if key in t:
            return name
    return t


def fail_key(msg):
    m = msg.lower()
    for key, name in [("too many replans", "too many replans"), ("time limit", "time limit"), ("pocketbot", "blocked by the Pocketbot"),
                      ("no room", "no room behind the cube"), ("too far outside", "robot left the arena"),
                      ("cube tag", "cube tag lost"), ("target tag", "target tag not seen"), ("cancelled", "cancelled"),
                      ("program stopped", "program stopped")]:
        if key in m:
            return name
    return m[:30]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", default=str(VISION_DIR / "results"))
    args = ap.parse_args()
    res = Path(args.results)
    out = res / "charts"
    out.mkdir(parents=True, exist_ok=True)
    cfg = load_config()
    W, H = cfg["field"]["field_width_mm"], cfg["field"]["field_height_mm"]
    tol = cfg.get("planning", {}).get("target_tol_mm", 60.0)

    runs = [r for r in read(res / "runs.csv") if r["result"] in ("success", "failed")]   # cancelled / aborted runs are not results
    det = read(res / "detection.csv")
    lines = []
    if runs:
        n = len(runs)
        ok = [r for r in runs if r["result"] == "success"]
        dur = [num(r["duration_s"]) for r in ok]
        rp = [int(r["replans"]) for r in runs]
        err = [num(r["final_error_mm"]) for r in ok if r["final_error_mm"]]
        lines += [f"push attempts: {n}", f"successes: {len(ok)} ({100 * len(ok) / n:.0f} %)",
                  f"mean duration of successes: {sum(dur) / max(len(dur), 1):.1f} s" + (f" (max {max(dur):.1f} s)" if dur else ""),
                  f"mean replans per attempt: {sum(rp) / n:.1f} (max {max(rp)})",
                  f"mean final distance of successes: {sum(err) / max(len(err), 1):.0f} mm"]

        # 1. success / failure per scenario
        order = ["centre", "edge", "corner", "centre + Pocketbot", "edge + Pocketbot", "corner + Pocketbot", "no plan"]
        cnt = {k: Counter() for k in order}
        for r in runs:
            cnt[scenario(r, W, H)][r["result"]] += 1
        names = [k for k in order if sum(cnt[k].values())]
        fig, ax = plt.subplots(figsize=(8, 4.2))
        for i, k in enumerate(names):
            s, f = cnt[k]["success"], cnt[k]["failed"]
            ax.bar(i, s, 0.55, color=OK, label="success" if i == 0 else None)
            ax.bar(i, f, 0.55, bottom=s, color=BAD, edgecolor="white", linewidth=2, label="failure" if i == 0 else None)
            ax.text(i, s + f + 0.1, f"{s}/{s + f}", ha="center", color=INK, fontsize=10)
        ax.set_xticks(range(len(names)), names, fontsize=9)
        ax.set_ylim(0, max(sum(cnt[k].values()) for k in names) * 1.25)
        ax.yaxis.get_major_locator().set_params(integer=True)
        ax.legend(frameon=False, loc="upper right")
        style(ax, "Push attempts by start position", ylabel="attempts")
        fig.tight_layout()
        fig.savefig(out / "success_by_scenario.png", dpi=160)
        plt.close(fig)

        # 2. where the cubes started
        fig, ax = plt.subplots(figsize=(5.4, 5.4))
        ax.add_patch(Rectangle((0, 0), W, H, fill=False, edgecolor=INK, linewidth=1.5))
        for r in runs:
            x, y = num(r["cube_x0"]), num(r["cube_y0"])
            if x is not None:
                good = r["result"] == "success"
                ax.scatter(x, y, s=70, color=OK if good else BAD, marker="o" if good else "X", edgecolor="white", linewidth=1.2, zorder=3)
            if r["pocket_x"] != "":
                ax.scatter(num(r["pocket_x"]), num(r["pocket_y"]), s=110, facecolor="none", edgecolor=INK, linewidth=1.2, zorder=2)
        tx = [num(r["target_x"]) for r in runs if r["target_x"] != ""]
        ty = [num(r["target_y"]) for r in runs if r["target_y"] != ""]
        if tx:
            ax.scatter(sum(tx) / len(tx), sum(ty) / len(ty), s=140, marker="*", color=INK, zorder=4)
            ax.annotate("target", (sum(tx) / len(tx), sum(ty) / len(ty)), textcoords="offset points", xytext=(8, 6), color=INK)
        ax.scatter([], [], s=70, color=OK, label="success")
        ax.scatter([], [], s=70, color=BAD, marker="X", label="failure")
        ax.scatter([], [], s=110, facecolor="none", edgecolor=INK, label="Pocketbot position")
        ax.set_xlim(-150, W + 150)
        ax.set_ylim(H + 150, -150)
        ax.set_aspect("equal")
        ax.legend(frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=3, fontsize=9)
        style(ax, "Cube start positions (field, mm)", "x (mm)", "y (mm)")
        ax.grid(color=GRID, linewidth=0.8)
        fig.tight_layout()
        fig.savefig(out / "start_positions.png", dpi=160)
        plt.close(fig)

        # 3. final distance to the target
        errs = [num(r["final_error_mm"]) for r in runs if r["final_error_mm"]]
        if errs:
            fig, ax = plt.subplots(figsize=(7, 3.8))
            ax.hist(errs, bins=min(12, max(3, len(errs))), color=OK, edgecolor="white", linewidth=2)
            ax.axvline(tol, color=INK, linewidth=1.5, linestyle="--")
            ax.text(tol, ax.get_ylim()[1] * 0.95, f" success limit {tol:.0f} mm", color=INK, va="top")
            ax.yaxis.get_major_locator().set_params(integer=True)
            style(ax, "Final distance from cube to target", "distance (mm)", "attempts")
            fig.tight_layout()
            fig.savefig(out / "final_distance.png", dpi=160)
            plt.close(fig)

        # 4. causes of replans and failures
        rc = Counter(reason_key(x) for r in runs for x in r["replan_reasons"].split(";") if x)
        fc = Counter(fail_key(r["message"]) for r in runs if r["result"] == "failed")
        if rc or fc:
            fig, axes = plt.subplots(1, 2, figsize=(10, 3.8))
            for ax, c, title, color in [(axes[0], rc, "Why the planner replanned", OK), (axes[1], fc, "Why attempts failed", BAD)]:
                items = c.most_common()[::-1]
                ax.barh([k for k, _ in items], [v for _, v in items], 0.55, color=color)
                for i, (_, v) in enumerate(items):
                    ax.text(v + 0.05, i, str(v), va="center", color=INK)
                ax.xaxis.get_major_locator().set_params(integer=True)
                if items:
                    ax.set_xlim(0, max(v for _, v in items) * 1.25)
                style(ax, title, "count")
                ax.grid(axis="x", color=GRID, linewidth=0.8)
                ax.grid(axis="y", visible=False)
                if not items:
                    ax.text(0.5, 0.5, "none", transform=ax.transAxes, ha="center", color=INK)
            fig.tight_layout()
            fig.savefig(out / "replan_and_failure_causes.png", dpi=160)
            plt.close(fig)

    # 5. detection reliability
    if det:
        names = ["robot", "cube", "target", "pocketbot"]
        rate = {nm: [] for nm in names}
        for d in det:
            rate[d["name"]].append(num(d["rate_pct"]))
        fig, ax = plt.subplots(figsize=(7, 3.8))
        vals = [sum(rate[nm]) / len(rate[nm]) if rate[nm] else 0 for nm in names]
        ax.bar(range(len(names)), vals, 0.55, color=OK)
        for i, v in enumerate(vals):
            ax.text(i, v + 1.5, f"{v:.0f} %", ha="center", color=INK)
        ax.set_xticks(range(len(names)), [f"{nm} (tag {i})" for nm, i in zip(names, [4, 6, 7, 5])])
        ax.set_ylim(0, 110)
        style(ax, "Share of frames in which each tag was detected", ylabel="% of frames")
        fig.tight_layout()
        fig.savefig(out / "detection_rate.png", dpi=160)
        plt.close(fig)
        tg = [d for d in det if d["name"] == "target"]
        if tg:
            lines.append(f"target tag position spread (it never moves): x {num(tg[-1]['std_x_mm']):.1f} mm, y {num(tg[-1]['std_y_mm']):.1f} mm (std, last session)")
        for nm in names:
            if rate[nm]:
                lines.append(f"detection rate {nm}: {sum(rate[nm]) / len(rate[nm]):.0f} % of frames (mean of {len(rate[nm])} sessions); "
                             "note: a tag hidden by the robot or cube counts as not detected")
    if runs:
        for nm, col in [("robot", "det_robot_pct"), ("cube", "det_cube_pct"), ("target", "det_target_pct"), ("pocketbot", "det_pocket_pct")]:
            v = [num(r[col]) for r in runs if r[col] != ""]
            if v:
                lines.append(f"detection during pushes, {nm}: {sum(v) / len(v):.0f} % of frames")

    (out / "summary.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines) if lines else "no data in " + str(res))
    print("charts written to", out)


if __name__ == "__main__":
    main()
