"""Low-level steering for a robot that can only turn in place or drive straight (F / L / R / S).

Shared by click-to-drive and the push planner. Poses are objects with x_mm, y_mm, yaw_deg
(workspace.ObjectPose). All angles are degrees in field coordinates (x right, y down).
"""

import math

TURN_ONLY_DEG = 25.0      # heading error above this: turn in place, below: drive forward
PULSE_DEG = 60.0          # error below this: turn in short pulses (camera latency -> no overshoot)


last_turn_err_deg = 0.0   # size of the heading error behind the latest turn_cmd / steer_to (the planner reads it)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def heading_deg(p, cal):
    """Direction the robot drives in: marker yaw plus the offset learned in the yaw test."""
    return wrap_deg(p.yaw_deg + cal["yaw_offset_deg"])


def bearing_deg(p, x, y):
    return math.degrees(math.atan2(y - p.y_mm, x - p.x_mm))


def turn_cmd(err, cal, tick):
    """Turn command for a heading error (target - current). Pulses when the error is small."""
    global last_turn_err_deg
    last_turn_err_deg = abs(err)
    turn = "L" if err * cal["turn_sign"] > 0 else "R"
    if abs(err) > PULSE_DEG:
        return turn
    return turn if tick % 3 == 0 else "S"      # pulse: 1 frame on, 2 off


def steer_to(p, cal, x, y, tick, cone=TURN_ONLY_DEG):
    err = wrap_deg(bearing_deg(p, x, y) - heading_deg(p, cal))
    if abs(err) <= cone:
        global last_turn_err_deg
        last_turn_err_deg = 0.0
        return "F"
    return turn_cmd(err, cal, tick)


class Approach:
    """Drive to a point. step() returns (command, outcome); outcome is None while running,
    then "reached" or "timeout". Every approach ends:
      - within arrive_mm -> reached
      - within near_mm: bearing is noisy, so accept the closest approach (moving away, or no
        progress for stall_s) instead of chasing the last centimetres
      - after timeout_s -> timeout
    """

    def __init__(self, x, y, now, arrive_mm=30.0, near_mm=70.0, near_cone=45.0, stall_s=2.5, timeout_s=45.0):
        self.x, self.y = x, y
        self.t0 = self.best_t = now
        self.best = float("inf")
        self.dist = float("inf")
        self.arrive_mm, self.near_mm, self.near_cone = arrive_mm, near_mm, near_cone
        self.stall_s, self.timeout_s = stall_s, timeout_s

    def step(self, p, cal, tick, now):
        if now - self.t0 > self.timeout_s:
            return "S", "timeout"
        if p is None:
            return "S", None
        self.dist = math.hypot(self.x - p.x_mm, self.y - p.y_mm)
        if self.dist < self.arrive_mm:
            return "S", "reached"
        cone = TURN_ONLY_DEG
        if self.dist < self.near_mm:
            if self.dist < self.best - 4:
                self.best, self.best_t = self.dist, now
            elif self.dist > self.best + 12 or now - self.best_t > self.stall_s:
                return "S", "reached"
            cone = self.near_cone
        return steer_to(p, cal, self.x, self.y, tick, cone), None
