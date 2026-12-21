"""Offline simulation of the push task: no camera, no robot.

  python3 vision/tools/sim_push.py                 # 100 random scenarios
  python3 vision/tools/sim_push.py -n 300 --pocketbot 0.5 --seed 3

A simple two-wheel robot model (drive straight / turn in place, one frame of command delay,
heading drift, camera noise) pushes a cube with its front edge. It exercises the real
PushTask from planner.py, so planning and replanning can be evaluated without hardware.
"""

import argparse
import math
import random
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import json

from control.planner import PushTask, plan_cfg

DT = 0.07            # camera frame interval (about 15 fps)
V_FWD = 90.0         # mm/s
W_TURN = 110.0       # deg/s
DRIFT = 1.5          # deg/s heading drift while driving straight
POS_NOISE = 2.0      # mm
YAW_NOISE = 1.5      # deg
CAL = {"yaw_offset_deg": 2.2, "turn_sign": 1}


def pose(mid, name, x, y, yaw, radius, rng, noisy=True):
    n = (lambda s: rng.gauss(0, s)) if noisy else (lambda s: 0.0)
    return SimpleNamespace(marker_id=mid, name=name, x_mm=x + n(POS_NOISE), y_mm=y + n(POS_NOISE),
                           yaw_deg=yaw + n(YAW_NOISE), radius_mm=radius)


def run_one(rng, pc, W, H, pocket_prob, verbose=False, cube_margin=165.0):
    def rnd(m):
        return rng.uniform(m, W - m), rng.uniform(m, H - m)

    while True:
        robot, cube, target = rnd(60), rnd(cube_margin), rnd(60)
        if (math.dist(robot, cube) > 150 and math.dist(cube, target) > 120):
            break
    pocket = None
    if rng.random() < pocket_prob:
        for _ in range(50):
            q = rnd(80)
            if all(math.dist(q, o) > 130 for o in (robot, cube, target)):
                pocket = q
                break
    theta = rng.uniform(-180, 180)          # true heading
    task = PushTask(W, H, pc, CAL, 0.0)
    cube0, task.pre_push_mm = cube, None      # how far the cube was knocked before the first push began
    cmd_prev = "S"
    t = 0.0
    quiet = verbose
    import io, contextlib
    buf = io.StringIO()
    with contextlib.redirect_stdout(sys.stdout if verbose else buf):
        while t < pc["task_timeout_s"] + 5 and not task.finished:
            # robot dynamics with the previous command
            if cmd_prev == "F":
                theta += DRIFT * DT
                robot = (robot[0] + V_FWD * DT * math.cos(math.radians(theta)),
                         robot[1] + V_FWD * DT * math.sin(math.radians(theta)))
            elif cmd_prev == "B":
                robot = (robot[0] - V_FWD * DT * math.cos(math.radians(theta)),
                         robot[1] - V_FWD * DT * math.sin(math.radians(theta)))
            elif cmd_prev == "L":
                theta += W_TURN * DT * CAL["turn_sign"]
            elif cmd_prev == "R":
                theta -= W_TURN * DT * CAL["turn_sign"]
            theta = (theta + 180) % 360 - 180
            # the robot body (a rectangle, front_offset ahead of and behind the tag, half width to the sides)
            # pushes the cube out of the way, also while it turns in place
            d = (math.cos(math.radians(theta)), math.sin(math.radians(theta)))
            rx = (cube[0] - robot[0]) * d[0] + (cube[1] - robot[1]) * d[1]
            ry = -(cube[0] - robot[0]) * d[1] + (cube[1] - robot[1]) * d[0]
            hx, hy = pc["front_offset_mm"] + 25.0, pc["robot_half_width_mm"] + 25.0
            if abs(rx) < hx and abs(ry) < hy:
                if hx - abs(rx) < hy - abs(ry):
                    rx = math.copysign(hx, rx)
                else:
                    ry = math.copysign(hy, ry)
                cube = (robot[0] + rx * d[0] - ry * d[1], robot[1] + rx * d[1] + ry * d[0])
            t += DT
            if task.state == "PUSH" and task.pre_push_mm is None:
                task.pre_push_mm = math.dist(cube, cube0)
            cmd_prev = task.update(
                t,
                pose(4, "robot", robot[0], robot[1], theta - CAL["yaw_offset_deg"], 90, rng),
                pose(6, "cube", cube[0], cube[1], 0, 30, rng),
                pose(7, "target", target[0], target[1], 0, 30, rng),
                pose(5, "pocketbot", pocket[0], pocket[1], 0, 60, rng) if pocket else None)
    err = math.dist(cube, target)
    ok = task.result == "success" and err < pc["near_tol_mm"] + 10
    return ok, task, t, err, pocket is not None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", type=int, default=100)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--pocketbot", type=float, default=0.5, help="probability that a Pocketbot is present")
    ap.add_argument("--cube-margin", type=float, default=165.0, help="keep the cube this far from the walls (small = stress test)")
    ap.add_argument("--verbose", action="store_true", help="print the task log (use with -n 1)")
    args = ap.parse_args()

    cfg = json.loads((Path(__file__).resolve().parents[1] / "config.json").read_text())
    pc = plan_cfg(cfg)
    W, H = cfg["field"]["field_width_mm"], cfg["field"]["field_height_mm"]
    rng = random.Random(args.seed)

    wins, times, replans, fails, with_pb, infeasible, knocked = 0, [], [], {}, [0, 0], 0, []
    for _ in range(args.n):
        ok, task, t, err, pb = run_one(rng, pc, W, H, args.pocketbot, args.verbose, args.cube_margin)
        with_pb[1] += pb
        if task.pre_push_mm is not None:
            knocked.append(task.pre_push_mm)
        if ok:
            wins += 1
            with_pb[0] += pb
            times.append(t)
            replans.append(task.replans)
        elif task.result == "failed" and task.t_state == 0.0 or (task.result == "failed" and task.replans == 0 and t < 1.0):
            infeasible += 1          # the planner said no before the robot moved
            fails["(planner, before moving) " + task.message] = fails.get("(planner, before moving) " + task.message, 0) + 1
        else:
            key = task.message if task.result == "failed" else f"reported success but cube {err:.0f} mm off"
            key = key.split("(last:")[0].strip()
            fails[key] = fails.get(key, 0) + 1
    feasible = args.n - infeasible
    print(f"scenarios {args.n}: planner found no plan before moving in {infeasible}; "
          f"of the other {feasible}, success {wins} ({100 * wins / max(feasible, 1):.0f}%)   "
          f"(with Pocketbot: {with_pb[0]}/{with_pb[1]} overall)")
    if times:
        print(f"success time: mean {sum(times) / len(times):.0f} s, max {max(times):.0f} s; "
              f"replans: mean {sum(replans) / len(replans):.1f}, max {max(replans)}")
    if knocked:
        print(f"cube knocked before the push started: mean {sum(knocked) / len(knocked):.0f} mm; more than 20 mm in {sum(k > 20 for k in knocked)} of {len(knocked)} runs")
    for k, v in sorted(fails.items(), key=lambda kv: -kv[1]):
        print(f"  failed x{v}: {k}")


if __name__ == "__main__":
    main()
