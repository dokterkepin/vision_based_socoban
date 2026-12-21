"""Push planner: drive the robot behind the cube, then push the cube to the target.

Pure logic, no camera or serial: update() takes the current poses and returns the command
('F','L','R','S'). That makes it testable in the simulator (sim_push.py).

Plan
  1. Push line: from the cube centre to the target. The robot must be on that line, behind
     the cube, pointing at the target.
  2. Approach: A* path on a grid from the robot to the push position, with the cube and the
     Pocketbot inflated by the robot's size so the robot never clips them. Path is smoothed.
  3. Align at the push position, then drive forward and push.
  4. Monitor every frame. If the robot leaves the push line, passes the cube, or the cube
     moves, replan from the current poses. Give up after max_replans or the time limit.
"""

import heapq
import math

from control import controller
from control.controller import Approach, heading_deg, turn_cmd, steer_to, wrap_deg

DEFAULTS = {
    "robot_half_width_mm": 55.0,   # half of the robot's width: clearance needed beside obstacles
    "front_offset_mm": 85.0,       # tag centre to the robot's front edge (measure this!)
    "clearance_mm": 25.0,          # gap between robot front and cube at the push position
    "cube_half_mm": 25.0,          # half of the cube's side
    "target_tol_mm": 60.0,         # cube centre within this of the target = success at once
    "near_tol_mm": 110.0,          # cube centre within this for settle_s seconds = good enough, finished
    "settle_s": 5.0,
    "grid_mm": 10.0,
    "arena_margin_mm": 150.0,      # the robot may drive this far outside the field rectangle (it is only the tag area, not a wall)
    "wall_margin_mm": 30.0,        # keep the robot centre this far inside the arena edge
    "obstacle_margin_mm": 15.0,
    "align_tol_deg": 10.0,
    "preapproach_mm": 90.0,        # first stop this far behind the push position, so sideways error is corrected before contact
    "lateral_tol_mm": 45.0,        # max sideways offset of the robot from the push line
    "max_replans": 8,
    "task_timeout_s": 180.0,
    "lost_cube_s": 5.0,
}


def plan_cfg(cfg):
    d = dict(DEFAULTS)
    d.update(cfg.get("planning", {}))
    return d


class PlanError(Exception):
    pass


def arena(W, H, pc):
    """Area the robot may use: the field rectangle plus arena_margin_mm on every side."""
    m = pc["arena_margin_mm"]
    return -m, -m, W + m, H + m


def seg_dist(a, b, p):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def astar(start, goal, bounds, circles, grid, wall):
    """circles: [(x, y, r)] already inflated. Returns a list of points start..goal."""
    x0, y0, x1, y1 = bounds
    nx, ny = int((x1 - x0) // grid) + 1, int((y1 - y0) // grid) + 1

    def cell(p):
        return (min(max(int(round((p[0] - x0) / grid)), 0), nx - 1), min(max(int(round((p[1] - y0) / grid)), 0), ny - 1))

    def free(c):
        x, y = x0 + c[0] * grid, y0 + c[1] * grid
        if x < x0 + wall or x > x1 - wall or y < y0 + wall or y > y1 - wall:
            return False
        return all(math.hypot(x - cx, y - cy) >= r for cx, cy, r in circles)

    s, g = cell(start), cell(goal)
    openq = [(0.0, s)]
    cost = {s: 0.0}
    prev = {}
    while openq:
        _, cur = heapq.heappop(openq)
        if cur == g:
            break
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nb = (cur[0] + dx, cur[1] + dy)
                if not (0 <= nb[0] < nx and 0 <= nb[1] < ny) or (nb != g and not free(nb)):
                    continue
                c = cost[cur] + math.hypot(dx, dy)
                if c < cost.get(nb, 1e18):
                    cost[nb] = c
                    prev[nb] = cur
                    h = math.hypot(g[0] - nb[0], g[1] - nb[1])
                    heapq.heappush(openq, (c + h, nb))
    if g not in prev and g != s:
        raise PlanError("no free path to the push position")
    cells = [g]
    while cells[-1] != s:
        cells.append(prev[cells[-1]])
    pts = [(x0 + c[0] * grid, y0 + c[1] * grid) for c in reversed(cells)]
    pts[0], pts[-1] = start, goal
    return pts


def smooth(pts, circles):
    """String pulling: skip waypoints whenever the straight segment is collision free."""
    def ok(a, b):
        return all(seg_dist(a, b, (cx, cy)) >= r for cx, cy, r in circles)
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not ok(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def turn_radius(pc):
    """Distance from the tag centre to the robot's far corners: what it sweeps when it turns in place."""
    return math.hypot(pc["front_offset_mm"], pc["robot_half_width_mm"])


def push_geometry(cube_xy, target_xy, pocket, W, H, pc):
    """Geometry of one straight push of the cube to target_xy. Returns (P, u, circles).
    Raises PlanError if the robot cannot get behind the cube or the line is blocked."""
    cx, cy = cube_xy
    tx, ty = target_xy
    d = math.hypot(tx - cx, ty - cy)
    if d < 1e-6:
        raise PlanError("cube is already on the target")
    u = ((tx - cx) / d, (ty - cy) / d)
    standoff = pc["front_offset_mm"] + pc["cube_half_mm"] + pc["clearance_mm"]
    P = (cx - u[0] * standoff, cy - u[1] * standoff)
    x0, y0, x1, y1 = arena(W, H, pc)
    wall = pc["wall_margin_mm"]
    if not (x0 + wall <= P[0] <= x1 - wall and y0 + wall <= P[1] <= y1 - wall):
        raise PlanError("no room behind the cube to push it toward the target (push position is outside the allowed area)")

    inflate = pc["robot_half_width_mm"] + pc["obstacle_margin_mm"]
    cube_r = pc["cube_half_mm"] * math.sqrt(2) + max(inflate, turn_radius(pc) + pc["obstacle_margin_mm"])   # turning in place sweeps the whole body
    circles = [(cx, cy, cube_r)]
    if pocket is not None:
        circles.append((pocket[0], pocket[1], pocket[2] + inflate))
        # the push line must stay clear of the Pocketbot: the robot body is wider than the cube, so its half width decides
        if seg_dist((cx, cy), (tx, ty), (pocket[0], pocket[1])) < pocket[2] + inflate:
            raise PlanError("the push line is blocked by the Pocketbot")
        if math.hypot(P[0] - pocket[0], P[1] - pocket[1]) < pocket[2] + inflate:
            raise PlanError("the push position is blocked by the Pocketbot")
        if math.hypot(tx - pocket[0], ty - pocket[1]) < pocket[2] + pc["cube_half_mm"]:
            raise PlanError("the target is under the Pocketbot")
    return P, u, circles


def choose_goal(cube_xy, target_xy, pocket, W, H, pc):
    """Where to push the cube next. Straight to the target if that push is possible; otherwise search for a
    chain of straight pushes (cube -> waypoint -> ... -> target) where every push is possible, with as few
    pushes as possible. Returns the end point of the first push (the target itself for a straight push)."""
    step, legs_max, turn_cost = 40.0, 4, 250.0       # waypoint grid (mm), most pushes in a chain, cost of one extra push (mm)
    try:
        push_geometry(cube_xy, target_xy, pocket, W, H, pc)
        return target_xy
    except PlanError as first:
        err = first
    nodes = [(x, y) for x in _frange(20.0, W - 20.0, step) for y in _frange(20.0, H - 20.0, step)]
    nodes = [n for n in nodes if math.dist(n, cube_xy) > 60 and math.dist(n, target_xy) > 60] + [target_xy]

    pc_safe = dict(pc, obstacle_margin_mm=pc["obstacle_margin_mm"] + 10.0)   # waypoints are reached only roughly: keep spare room

    def ok(a, b):
        if math.dist(a, b) < 60:
            return False
        try:
            push_geometry(a, b, pocket, W, H, pc_safe)
            return True
        except PlanError:
            return False

    # Dijkstra over (waypoint, number of pushes so far); cost = path length + a penalty per push
    start = (cube_xy, 0)
    best = {start: 0.0}
    prev = {}
    heap = [(0.0, 0, cube_xy, 0)]
    uid = 1
    goal_state = None
    while heap:
        cost, _, node, legs = heapq.heappop(heap)
        if cost > best.get((node, legs), 1e18):
            continue                              # an older, worse entry
        if node == target_xy:
            goal_state = (node, legs)
            break
        if legs >= legs_max:
            continue
        for nxt in nodes:
            if nxt == node or not ok(node, nxt):
                continue
            c = cost + math.dist(node, nxt) + turn_cost
            key = (nxt, legs + 1)
            if c < best.get(key, 1e18):
                best[key] = c
                prev[key] = (node, legs)
                uid += 1
                heapq.heappush(heap, (c, uid, nxt, legs + 1))
    if goal_state is None:
        raise err
    state = goal_state                       # walk back to the first push
    while prev[state][0] != cube_xy or prev[state][1] != 0:
        state = prev[state]
    first_end = state[0]
    print(f"push chain: {len(_chain(prev, goal_state, cube_xy))} pushes via {first_end[0]:.0f},{first_end[1]:.0f}"
          if first_end != target_xy else "push chain: straight")
    return first_end


def _chain(prev, state, cube_xy):
    out = [state[0]]
    while prev[state][0] != cube_xy or prev[state][1] != 0:
        state = prev[state]
        out.append(state[0])
    return out


def _frange(a, b, step):
    n = int((b - a) // step) + 1
    return [a + i * step for i in range(n)]


def make_plan(robot_xy, cube_xy, target_xy, pocket, W, H, pc):
    """Returns dict(route=[...], push_pos=(x,y), u=(ux,uy)). Raises PlanError with the reason."""
    P, u, circles = push_geometry(cube_xy, target_xy, pocket, W, H, pc)
    bounds = arena(W, H, pc)
    x0, y0, x1, y1 = bounds
    wall = pc["wall_margin_mm"]
    cx, cy = cube_xy
    start = robot_xy
    prefix = []
    for ccx, ccy, r in circles:             # robot starts inside an inflated zone: back out first
        dd = math.hypot(start[0] - ccx, start[1] - ccy)
        if dd < r:
            k = (r + 8.0) / max(dd, 1e-6)
            start = (ccx + (start[0] - ccx) * k, ccy + (start[1] - ccy) * k)
            prefix.append(start)
    start = (min(max(start[0], x0 + wall), x1 - wall), min(max(start[1], y0 + wall), y1 - wall))
    standoff = pc["front_offset_mm"] + pc["cube_half_mm"] + pc["clearance_mm"]
    stage = P
    for extra in range(int(pc["preapproach_mm"]), 0, -10):      # furthest staging point that is still inside the arena
        q = (cx - u[0] * (standoff + extra), cy - u[1] * (standoff + extra))
        if x0 + wall <= q[0] <= x1 - wall and y0 + wall <= q[1] <= y1 - wall and all(
                math.hypot(q[0] - ex, q[1] - ey) >= r for ex, ey, r in circles[1:]):
            stage = q
            break
    path = astar(start, stage, bounds, circles, pc["grid_mm"], wall)
    route = smooth(path, circles)
    route = [robot_xy] + prefix + route[1:] if prefix else route
    return {"route": route, "push_pos": P, "u": u}


class PushTask:
    """State machine: PLAN -> APPROACH -> ALIGN -> PUSH -> DONE, or FAILED with a reason."""

    def __init__(self, W, H, pc, cal, now):
        self.W, self.H, self.pc, self.cal = W, H, pc, cal
        self.t0 = self.cube_seen = now
        self.state = "PLAN"
        self.route, self.wp, self.push_pos = [], 0, None
        self.target = self.cube = self.pocket = None
        self.goal = None              # current push goal: the target, or a corner of an L-shaped push
        self.planned_cube = None
        self.planned_pocket = None
        self.approach = None
        self.replans = 0
        self.replan_reasons = []      # why each replan happened (for the evaluation data)
        self.start_info = None        # poses at the first plan: robot, cube, target, pocketbot
        self.near_since = None
        self.tick = 0
        self.back_frames = 0          # frames spent driving away from the cube before a turn
        self.t_state = now
        self.result = None            # "success" / "failed" when finished
        self.message = "starting"
        self.final_error_mm = None

    # ---- bookkeeping
    @property
    def finished(self):
        return self.state in ("DONE", "FAILED")

    def _set(self, state, now):
        self.state, self.t_state = state, now

    def _finish(self, ok, msg, now):
        self.result = "success" if ok else "failed"
        self.message = msg
        self._set("DONE" if ok else "FAILED", now)
        print(("TASK SUCCESS: " if ok else "TASK FAILED: ") + msg)
        return "S"

    def _replan(self, why, now):
        self.replans += 1
        self.replan_reasons.append(why)
        print(f"replan {self.replans}: {why}")
        if self.replans > self.pc["max_replans"]:
            return self._finish(False, f"too many replans (last: {why})", now)
        self._set("PLAN", now)
        return "S"

    def status(self):
        if self.finished:
            return f"{self.result.upper()}: {self.message}"
        extra = f" wp {min(self.wp + 1, len(self.route))}/{len(self.route)}" if self.state == "APPROACH" else ""
        return f"{self.state}{extra}  replans {self.replans}"

    # ---- main entry: called once per camera frame
    def update(self, now, robot, cube, target, pocket):
        """robot/cube/target/pocket: pose objects (x_mm, y_mm, yaw_deg, radius_mm) or None. Returns F/B/L/R/S.
        Never turns in place close to the cube (the robot's corners would sweep into it): drives away first."""
        controller.last_turn_err_deg = 0.0
        cmd = self._update(now, robot, cube, target, pocket)
        if robot is None or self.cube is None or self.finished or self.state not in ("APPROACH", "ALIGN", "PUSH"):
            self.back_frames = 0
            return cmd
        d = math.hypot(robot.x_mm - self.cube[0], robot.y_mm - self.cube[1])
        safe = turn_radius(self.pc) + self.pc["cube_half_mm"] + 10.0
        if controller.last_turn_err_deg > 25.0 and d < safe and self.back_frames < 90:
            self.back_frames += 1
            ahead = abs(wrap_deg(math.degrees(math.atan2(self.cube[1] - robot.y_mm, self.cube[0] - robot.x_mm))
                                 - heading_deg(robot, self.cal))) < 90.0
            return "B" if ahead else "F"       # cube in front: back up; cube behind: drive forward, away from it
        if d >= safe:
            self.back_frames = 0
        return cmd

    def _update(self, now, robot, cube, target, pocket):
        pc = self.pc
        if self.finished:
            return "S"
        self.tick += 1
        if target is not None and self.target is None:
            self.target = (target.x_mm, target.y_mm)      # the target never moves during a task: take it once, ignore later (often half-covered) detections
        if cube is not None:
            self.cube = (cube.x_mm, cube.y_mm)
            self.cube_seen = now
        if pocket is not None:
            self.pocket = (pocket.x_mm, pocket.y_mm, pocket.radius_mm)

        if now - self.t0 > pc["task_timeout_s"]:
            return self._finish(False, f"time limit {pc['task_timeout_s']:.0f} s reached", now)
        if self.target is None:
            if now - self.t0 > 3.0:
                return self._finish(False, "target tag (7) not visible", now)
            return "S"
        if self.cube is None or now - self.cube_seen > pc["lost_cube_s"]:
            if self.cube is None and now - self.t0 <= 3.0:
                return "S"
            return self._finish(False, "cube tag (6) not visible", now)
        x0, y0, x1, y1 = arena(self.W, self.H, pc)
        if robot is not None and not (x0 - 50 <= robot.x_mm <= x1 + 50 and y0 - 50 <= robot.y_mm <= y1 + 50):
            return self._finish(False, "robot went too far outside the field", now)

        err = math.hypot(self.cube[0] - self.target[0], self.cube[1] - self.target[1])
        self.final_error_mm = err
        if err < pc["target_tol_mm"]:
            return self._finish(True, f"cube is {err:.0f} mm from the target", now)
        if err < pc["near_tol_mm"]:
            if self.near_since is None:
                self.near_since = now
            elif now - self.near_since >= pc["settle_s"]:
                return self._finish(True, f"cube is {err:.0f} mm from the target (close enough for {pc['settle_s']:.0f} s)", now)
        else:
            self.near_since = None
        if robot is None:
            return "S"

        if now - getattr(self, "_dbg", 0.0) > 1.0:
            self._dbg = now
            wp = f" -> wp ({self.route[self.wp][0]:.0f},{self.route[self.wp][1]:.0f})" if self.state == "APPROACH" and self.wp < len(self.route) else ""
            print(f"  [{self.state}] robot ({robot.x_mm:.0f},{robot.y_mm:.0f}) {robot.yaw_deg:.0f}deg cube ({self.cube[0]:.0f},{self.cube[1]:.0f}){wp}")
        for _ in range(3):                    # PLAN may chain into APPROACH in the same frame
            if self.state == "PLAN":
                try:
                    self.goal = choose_goal(self.cube, self.target, self.pocket, self.W, self.H, pc)
                    if self.goal != self.target:
                        print(f"L-shaped push: first to ({self.goal[0]:.0f}, {self.goal[1]:.0f}), then to the target")
                    plan = make_plan((robot.x_mm, robot.y_mm), self.cube, self.goal, self.pocket, self.W, self.H, pc)
                except PlanError as e:
                    return self._finish(False, str(e), now)
                self.route, self.push_pos = plan["route"], plan["push_pos"]
                self.wp = 1
                self.planned_cube = self.cube
                if self.start_info is None:
                    self.start_info = {"robot": (robot.x_mm, robot.y_mm), "cube": self.cube,
                                       "target": self.target, "pocket": self.pocket}
                self.planned_pocket = self.pocket
                self.approach = None
                self._set("APPROACH", now)
                print(f"plan: {len(self.route) - 1} segment(s), push position ({self.push_pos[0]:.0f}, {self.push_pos[1]:.0f})")
            else:
                break

        if self.state in ("APPROACH", "ALIGN", "PUSH") and self.pocket is not None:
            pp = self.planned_pocket          # the Pocketbot drives by itself: plan again if it moved to a new place
            if pp is None or math.hypot(self.pocket[0] - pp[0], self.pocket[1] - pp[1]) > 60.0:
                return self._replan("the Pocketbot moved", now)

        if self.state == "APPROACH":
            moved = math.hypot(self.cube[0] - self.planned_cube[0], self.cube[1] - self.planned_cube[1])
            near = math.hypot(robot.x_mm - self.cube[0], robot.y_mm - self.cube[1]) < 200.0
            if moved > 60.0 and not near:        # near the cube the robot itself may have nudged it: ALIGN uses the live cube pose
                return self._replan("cube moved", now)
            if self.wp >= len(self.route):
                self._set("ALIGN", now)
            else:
                if self.approach is None:
                    last = self.wp == len(self.route) - 1
                    wx, wy = self.route[self.wp]
                    self.approach = Approach(wx, wy, now, arrive_mm=25.0 if last else 45.0, near_mm=60.0 if last else 0.0)
                cmd, outcome = self.approach.step(robot, self.cal, self.tick, now)
                if outcome == "reached":
                    self.wp += 1
                    self.approach = None
                elif outcome == "timeout":
                    return self._replan("approach timed out", now)
                return cmd

        if self.goal is not None and self.goal != self.target and self.state in ("ALIGN", "PUSH") \
                and math.hypot(self.cube[0] - self.goal[0], self.cube[1] - self.goal[1]) < min(35.0, pc["target_tol_mm"]):
            print("corner reached, pushing along the second leg")
            self._set("PLAN", now)
            return "S"
        gx, gy = self.goal if self.goal is not None else self.target
        ux, uy = (gx - self.cube[0]), (gy - self.cube[1])
        n = math.hypot(ux, uy)
        ux, uy = ux / n, uy / n
        want = math.degrees(math.atan2(uy, ux))
        herr = wrap_deg(want - heading_deg(robot, self.cal))

        if self.state == "ALIGN":
            if abs(herr) <= pc["align_tol_deg"]:
                self._set("PUSH", now)
            elif now - self.t_state > 20.0:
                return self._replan("align timed out", now)
            else:
                return turn_cmd(herr, self.cal, self.tick)

        if self.state == "PUSH":
            rx, ry = robot.x_mm - self.cube[0], robot.y_mm - self.cube[1]
            along = -(rx * ux + ry * uy)               # cube distance ahead of the robot, along the push line
            lateral = rx * uy - ry * ux                # sideways offset of the robot from the line
            standoff = pc["front_offset_mm"] + pc["cube_half_mm"]
            if along < 0:
                return self._replan("robot passed the cube", now)
            if abs(lateral) > 2 * pc["lateral_tol_mm"] and abs(herr) > 60.0:
                return self._replan(f"robot is {abs(lateral):.0f} mm off the push line", now)
            if along > standoff + pc["preapproach_mm"] + 150:
                return self._replan("robot is far from the cube", now)
            # pure pursuit: aim at the point on the push line 100 mm ahead of the robot's own position on
            # that line, so any sideways offset is steered out smoothly while driving into the cube
            s_rob = -along
            aim = (self.cube[0] + ux * (s_rob + 100.0), self.cube[1] + uy * (s_rob + 100.0))
            return steer_to(robot, self.cal, aim[0], aim[1], self.tick, cone=12.0)
        return "S"
