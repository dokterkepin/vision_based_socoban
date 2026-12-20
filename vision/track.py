"""Live robot detection and workspace map.

  python3 vision/track.py                 # camera from config.json
  python3 vision/track.py --log run1.csv  # also log poses to vision/output/run1.csv
  python3 vision/track.py --drive         # click a point on the map: the robot drives there
  python3 vision/track.py --push          # press g: the robot pushes the cube (tag 6) to the target (tag 7)

Windows: "camera" (detections drawn on the image) and "map" (top-down workspace).
Keys: q quit (stops the robot), s save screenshots, g start the push task, space = stop and cancel.
"""

import argparse
import csv
import json
import math
import subprocess
import textwrap
import time
from dataclasses import replace

import cv2
import numpy as np

from control.controller import Approach, wrap_deg
from control.planner import PushTask, plan_cfg
from control.robot import Robot
from perception.workspace import VISION_DIR, Workspace, load_config

MAP_PX_PER_MM = 1.0   # changed at runtime to fit the window
MAP_MARGIN_PX = 28
ROBOT_ID = 4
# How long (s) the last known pose of a hidden tag is still used. The robot moves, so it is
# only trusted briefly; the cube, target and Pocketbot are mostly still, so they are kept longer.
HOLD_S = {4: 1.0, 6: 60.0, 7: 3600.0, 5: 60.0}

def open_camera(cam):
    src = str(cam["source"])
    idx = src.replace("/dev/video_c920", "")
    cap = cv2.VideoCapture(int(idx) if idx.isdigit() else src, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cam["width"])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cam["height"])
    cap.set(cv2.CAP_PROP_FPS, cam["fps"])
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        raise RuntimeError(f"could not open camera {src}")
    tune_camera(cap, cam, src)
    return cap


def v4l2_set(dev, controls):
    """Set UVC controls with v4l2-ctl. Failures only warn (the camera still works untuned)."""
    arg = ",".join(f"{k}={v}" for k, v in controls.items())
    try:
        r = subprocess.run(["v4l2-ctl", "-d", dev, "--set-ctrl", arg], capture_output=True, text=True, timeout=5)
        if r.returncode != 0:
            print(f"warning: v4l2-ctl {arg}: {r.stderr.strip()}")
    except (OSError, subprocess.TimeoutExpired) as e:
        print(f"warning: could not run v4l2-ctl ({e}); camera left on its automatic settings")


def tune_camera(cap, cam, src):
    """Remove the camera's own automatic behaviours that make tag detection flicker.

    - v4l2_controls from config.json (e.g. 50 Hz mains filter, fixed frame rate)
    - autofocus runs for a moment, then is locked, so the image does not refocus mid-run
    """
    dev = src if src.startswith("/dev/") else f"/dev/video{src}"
    controls = cam.get("v4l2_controls")
    if controls:
        v4l2_set(dev, controls)
    if cam.get("lock_focus", True):
        v4l2_set(dev, {"focus_automatic_continuous": 1})
        end = time.monotonic() + 3.0
        while time.monotonic() < end:          # let autofocus settle on the table
            cap.read()
        v4l2_set(dev, {"focus_automatic_continuous": 0})


def draw_camera(frame, ws, markers, poses, fps, detect_ms, ui=1.0):
    # field outline through the four field tag centers
    if len(ws.field_pixels) == 4:
        pts = np.array([ws.field_pixels[i] for i in ws.corner_ids], dtype=np.int32)
        cv2.polylines(frame, [pts], True, (0, 255, 255), max(1, int(2 * ui)))
    for i in ws.corner_ids:
        if i in markers:
            c = markers[i].astype(np.int32)
            cv2.polylines(frame, [c], True, (0, 255, 255), max(1, int(2 * ui)))
            cv2.putText(frame, f"F{i}", tuple(c[0] + [0, -8]), cv2.FONT_HERSHEY_SIMPLEX, 0.8 * ui, (0, 255, max(1, int(255 * ui))), 2)

    # tags seen but not placed on the map (no field pose yet, or unknown id): outline them anyway
    placed = {p.marker_id for p in poses}
    for i, corners in markers.items():
        if i in ws.corner_ids or i in placed:
            continue
        c = corners.astype(np.int32)
        cv2.polylines(frame, [c], True, (0, 255, 0), max(1, int(3 * ui)))
        cv2.putText(frame, f"ID {i}", tuple(c[0] + [0, -10]), cv2.FONT_HERSHEY_SIMPLEX, 0.9 * ui, (0, 0, max(1, int(0 * ui))), 5)
        cv2.putText(frame, f"ID {i}", tuple(c[0] + [0, -10]), cv2.FONT_HERSHEY_SIMPLEX, 0.9 * ui, (0, 255, max(1, int(0 * ui))), 2)

    for p in poses:
        c = markers[p.marker_id].astype(np.int32)
        color = tuple(int(v) for v in p.color)
        cv2.polylines(frame, [c], True, color, max(1, int(3 * ui)))
        top_mid = ((c[0] + c[1]) / 2).astype(int)
        center = np.array(p.pixel).astype(int)
        cv2.arrowedLine(frame, tuple(center), tuple(center + 2 * (top_mid - center)), color, max(1, int(3 * ui)), tipLength=0.3)
        label = f"{p.name} #{p.marker_id}  ({p.x_mm:.0f}, {p.y_mm:.0f}) mm  {p.yaw_deg:.0f} deg"
        cv2.putText(frame, label, (center[0] + 30, center[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.8 * ui, (0, 0, max(1, int(0 * ui))), 5)
        cv2.putText(frame, label, (center[0] + 30, center[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.8 * ui, color, max(1, int(2 * ui)))

    status_color = {"live": (0, 200, 0), "locked": (0, 200, 0), "held": (0, 200, 255), "none": (0, 0, 255)}[ws.field_status]
    status = f"field: {ws.field_status}   objects: {len(poses)}   {fps:.1f} fps   detect {detect_ms:.0f} ms"
    seen = sorted(markers)
    missing = [i for i in ws.corner_ids if i not in markers]
    info = f"tags seen: {seen}" + (f"   field tags missing: {missing}" if missing else "")
    cv2.putText(frame, info, (int(20 * ui), int(80 * ui)), cv2.FONT_HERSHEY_SIMPLEX, 0.8 * ui, (0, 0, max(1, int(0 * ui))), 5)
    cv2.putText(frame, info, (int(20 * ui), int(80 * ui)), cv2.FONT_HERSHEY_SIMPLEX, 0.8 * ui, (255, 255, max(1, int(255 * ui))), 2)
    cv2.putText(frame, status, (int(20 * ui), int(40 * ui)), cv2.FONT_HERSHEY_SIMPLEX, 1.0 * ui, (0, 0, max(1, int(0 * ui))), 6)
    cv2.putText(frame, status, (int(20 * ui), int(40 * ui)), cv2.FONT_HERSHEY_SIMPLEX, 1.0 * ui, status_color, max(1, int(2 * ui)))


def draw_map(ws, poses, map_width_px=900, goal=None, task=None):
    scale = (map_width_px - 2 * MAP_MARGIN_PX) / ws.width_mm
    h_px = int(ws.height_mm * scale + 2 * MAP_MARGIN_PX)
    img = np.full((h_px, map_width_px, 3), 255, np.uint8)

    def to_px(x, y):
        return int(MAP_MARGIN_PX + x * scale), int(MAP_MARGIN_PX + y * scale)

    # 50 mm grid
    for x in np.arange(0, ws.width_mm + 1, 50):
        cv2.line(img, to_px(x, 0), to_px(x, ws.height_mm), (235, 235, 235), 1)
    for y in np.arange(0, ws.height_mm + 1, 50):
        cv2.line(img, to_px(0, y), to_px(ws.width_mm, y), (235, 235, 235), 1)
    cv2.rectangle(img, (2, 2), (map_width_px - 3, h_px - 3), (210, 210, 210), 1)     # edge of the usable arena
    cv2.rectangle(img, to_px(0, 0), to_px(ws.width_mm, ws.height_mm), (0, 0, 0), 2)
    for i, (x, y) in ws.field_world.items():
        cv2.putText(img, f"F{i}", (to_px(x, y)[0] - 12, to_px(x, y)[1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 150, 150), 1)
    cv2.arrowedLine(img, to_px(0, 0), to_px(80, 0), (0, 0, 255), 2, tipLength=0.2)
    cv2.arrowedLine(img, to_px(0, 0), to_px(0, 80), (0, 160, 0), 2, tipLength=0.2)

    for p in poses:
        color = tuple(int(v) for v in p.color)
        c = to_px(p.x_mm, p.y_mm)
        cv2.circle(img, c, max(3, int(p.radius_mm * scale)), color, 2)
        yaw = math.radians(p.yaw_deg)
        tip = to_px(p.x_mm + p.radius_mm * math.cos(yaw), p.y_mm + p.radius_mm * math.sin(yaw))
        cv2.arrowedLine(img, c, tip, color, 2, tipLength=0.3)
        cv2.putText(img, f"{p.name} ({p.x_mm:.0f},{p.y_mm:.0f}) {p.yaw_deg:.0f}deg",
                    (c[0] + 8, c[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    if goal is not None:
        g = to_px(*goal)
        cv2.drawMarker(img, g, (0, 0, 255), cv2.MARKER_CROSS, 22, 2)
        for p in poses:
            if p.marker_id == 4:
                cv2.line(img, to_px(p.x_mm, p.y_mm), g, (0, 0, 255), 1)
    if task is not None:
        if task.target is not None:
            cv2.circle(img, to_px(*task.target), max(3, int(task.pc["target_tol_mm"] * scale)), (200, 0, 200), 1)
        if task.route and not task.finished:
            pts = np.array([to_px(x, y) for x, y in task.route], dtype=np.int32)
            cv2.polylines(img, [pts], False, (255, 120, 0), 2)
            cv2.drawMarker(img, to_px(*task.route[-1]), (255, 120, 0), cv2.MARKER_DIAMOND, 12, 2)
        if task.cube is not None and task.goal is not None and not task.finished:
            cv2.line(img, to_px(*task.cube), to_px(*task.goal), (0, 0, 255), 1, cv2.LINE_AA)
            cv2.drawMarker(img, to_px(*task.goal), (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
        color = (0, 140, 0) if task.result == "success" else (0, 0, 255) if task.result == "failed" else (0, 0, 0)
        lines = textwrap.wrap(task.status(), max(20, int(map_width_px / 8)))
        for k, line in enumerate(lines):
            cv2.putText(img, line, (8, h_px - 8 - 16 * (len(lines) - 1 - k)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    return img


def circ_mean_deg(vals):
    r = np.radians(vals)
    return math.degrees(math.atan2(np.sin(r).mean(), np.cos(r).mean()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None)
    ap.add_argument("--source", default=None, help="override camera source")
    ap.add_argument("--display-scale", type=float, default=0.35, help="size of the text and outlines drawn on the camera view (smaller = bigger text); does NOT change the window size, use --win-width")
    ap.add_argument("--map-width", type=int, default=520, help="resolution the map is drawn at, in pixels (window size is separate)")
    ap.add_argument("--win-width", type=int, default=340, help="camera window width in pixels (fixed; set it bigger or smaller here)")
    ap.add_argument("--map-win-width", type=int, default=240, help="map window width in pixels (fixed; set it bigger or smaller here)")
    ap.add_argument("--log", default=None, help="CSV file name written to vision/output/")
    ap.add_argument("--drive", action="store_true", help="click a goal on the map, robot drives there")
    ap.add_argument("--push", action="store_true", help="drive mode plus the push task (key g); implies --drive")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--speed", type=int, default=120, help="robot PWM 80..255")
    ap.add_argument("--skip-cal", action="store_true", help="reuse output/drive_cal.json instead of the yaw test")
    args = ap.parse_args()
    args.drive = args.drive or args.push

    cfg = load_config(args.config)
    if args.source:
        cfg["camera"]["source"] = args.source
    ws = Workspace(cfg)
    cam = cfg["camera"]
    if (cam["width"], cam["height"]) != ws.calib_size:
        raise ValueError(f"camera resolution {(cam['width'], cam['height'])} does not match calibration {ws.calib_size}")

    cap = open_camera(cam)
    out_dir = VISION_DIR / "output"
    out_dir.mkdir(exist_ok=True)

    log_writer = None
    if args.log:
        log_file = open(out_dir / args.log, "w", newline="")
        log_writer = csv.writer(log_file)
        log_writer.writerow(["t_s", "id", "name", "x_mm", "y_mm", "yaw_deg", "field_status"])

    robot = Robot(args.port, speed=args.speed) if args.drive else None
    last_seen = {}      # marker id -> (last pose, time it was seen)
    state = {"goal": None, "approach": None, "task": None, "poses": {}, "start_push": False, "quit": False, "last": time.monotonic(), "fps": 0.0}
    t0 = state["last"]
    pcfg = plan_cfg(cfg)
    arena_m = pcfg["arena_margin_mm"]      # the robot may use this much space around the field rectangle
    global MAP_MARGIN_PX
    MAP_MARGIN_PX = int(arena_m * args.map_width / (ws.width_mm + 2 * arena_m))   # room to draw the arena around the field
    map_scale = (args.map_width - 2 * MAP_MARGIN_PX) / ws.width_mm

    def on_mouse(event, px, py, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or robot is None:
            return
        x = (px * map_k - MAP_MARGIN_PX) / map_scale
        y = (py * map_k - MAP_MARGIN_PX) / map_scale
        if -arena_m <= x <= ws.width_mm + arena_m and -arena_m <= y <= ws.height_mm + arena_m:
            if state["task"] is not None and not state["task"].finished:
                print("push task running: press space to cancel it first")
                return
            state["goal"] = (x, y)
            state["approach"] = Approach(x, y, time.monotonic())
            print(f"goal set: ({x:.0f}, {y:.0f}) mm")
        else:
            print("goal is outside the allowed area, ignored")

    # Plain fixed-size windows with normal title bars (no Qt toolbar), like the other project's
    # detect_markers.py, so the window manager can move them. We scale the images ourselves, so
    # clicks on the map are converted back with map_k.
    flags = cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL
    cv2.namedWindow("camera", flags)
    cv2.namedWindow("map", flags)
    map_k = args.map_width / args.map_win_width        # map image pixels per shown pixel
    cam_show_w = args.win_width
    cam_show_h = int(args.win_width * cam["height"] / cam["width"])
    map_h = ws.height_mm * map_scale + 2 * MAP_MARGIN_PX
    map_show_h = int(args.map_win_width * map_h / args.map_width)
    cv2.moveWindow("camera", 40, 80)
    cv2.moveWindow("map", 40 + args.win_width + 60, 80)
    cv2.setMouseCallback("map", on_mouse)

    def read_frame():
        """cap.read() that survives a USB glitch: stop the robot, reopen the camera, give up after 10 s."""
        nonlocal cap
        ok, frame = cap.read()
        if ok:
            return frame
        if robot:
            robot.stop()
        print("camera lost - robot stopped, trying to reconnect ...")
        cap.release()
        for _ in range(10):
            time.sleep(1.0)
            try:
                cap = open_camera(cam)
                ok, frame = cap.read()
                if ok:
                    print("camera reconnected")
                    return frame
                cap.release()
            except RuntimeError:
                pass
        raise RuntimeError("camera read failed and did not come back in 10 s (check the USB cable/port)")

    def frame_step():
        """Grab + detect + draw one frame. Returns the robot pose (or None) for this frame."""
        frame = read_frame()
        t_detect = time.monotonic()
        markers, poses = ws.process(frame)
        detect_ms = (time.monotonic() - t_detect) * 1000
        now = time.monotonic()
        state["fps"] = 0.9 * state["fps"] + 0.1 * (1.0 / max(now - state["last"], 1e-6))
        state["last"] = now

        if log_writer:
            for p in poses:
                log_writer.writerow([f"{now - t0:.3f}", p.marker_id, p.name, f"{p.x_mm:.1f}",
                                     f"{p.y_mm:.1f}", f"{p.yaw_deg:.1f}", ws.field_status])

        # Remember the last good pose of every object; if a tag is hidden for a moment
        # (e.g. the robot covers the cube), keep using its last pose instead of losing it.
        merged = {}
        if ws.field_status != "none":
            for p in poses:
                last_seen[p.marker_id] = (p, now)
            for mid, (p, t) in last_seen.items():
                age = now - t
                if age < 0.05:
                    merged[mid] = p
                elif age < HOLD_S.get(mid, 5.0):
                    merged[mid] = replace(p, name=p.name + " (last)")
        state["poses"] = merged
        draw_camera(frame, ws, markers, poses, state["fps"], detect_ms, max(1.0, 0.5 / args.display_scale))
        cv2.imshow("camera", cv2.resize(frame, (cam_show_w, cam_show_h), interpolation=cv2.INTER_AREA))
        map_img = draw_map(ws, list(merged.values()), args.map_width, state["goal"], state["task"])
        cv2.imshow("map", cv2.resize(map_img, (args.map_win_width, map_show_h), interpolation=cv2.INTER_AREA))

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            state["quit"] = True
        elif key == ord(" "):
            state["goal"] = None
            state["task"] = None
        elif key == ord("g"):
            state["start_push"] = True
        elif key == ord("r"):
            ws.unlock_field()
            print("field pose unlocked, measuring it again")
        elif key == ord("s"):
            stamp = time.strftime("%Y%m%d_%H%M%S")
            cv2.imwrite(str(out_dir / f"camera_{stamp}.png"), frame)
            cv2.imwrite(str(out_dir / f"map_{stamp}.png"), map_img)
            print(f"saved screenshots {stamp}")
        if ws.field_status == "none":
            return None                       # no field pose has ever been found; "held" (last good pose) is fine, the field does not move
        for p in poses:
            if p.marker_id == ROBOT_ID:
                return p
        return None

    def pump(seconds, cmd="S"):
        """Run frames for `seconds`, re-sending cmd each frame. Returns robot poses seen."""
        seen = []
        end = time.monotonic() + seconds
        while time.monotonic() < end and not state["quit"]:
            p = frame_step()
            if p is not None and cmd != "S" and not inside(p):
                robot.stop()
                raise RuntimeError("robot went too far outside the field during the test")
            robot.send(cmd)
            if p is not None:
                seen.append(p)
        return seen

    def inside(p):
        # the field rectangle is only the tag area, not a wall: allow the whole arena plus a safety band
        lim = arena_m + 50.0
        return -lim <= p.x_mm <= ws.width_mm + lim and -lim <= p.y_mm <= ws.height_mm + lim

    def settled_pose(seconds=0.8, need=5, timeout=6.0):
        """Wait `seconds` for the robot to stop moving, then average the next `need` tracked frames.

        Counts frames, not time, so a slow camera (a few fps) does not make it give up early.
        """
        pump(seconds, "S")
        tail = []
        end = time.monotonic() + timeout
        while len(tail) < need and time.monotonic() < end and not state["quit"]:
            p = frame_step()
            robot.send("S")
            if p is not None:
                tail.append(p)
        if len(tail) < need:
            raise RuntimeError(f"robot tag not tracked: only {len(tail)} of {need} good frames in {timeout:.0f} s "
                               f"(field status: {ws.field_status}) - check the tag is visible and the field tags are in view")
        return (float(np.mean([p.x_mm for p in tail])), float(np.mean([p.y_mm for p in tail])),
                circ_mean_deg([p.yaw_deg for p in tail]))

    def calibrate():
        """Drive forward + turn left briefly to learn (yaw_offset_deg, turn_sign)."""
        print("yaw test: keep the area in front of the robot clear...")
        x0, y0, yaw0 = settled_pose(1.0)
        pump(0.4, "F")
        x1, y1, _ = settled_pose(0.8)
        dist = math.hypot(x1 - x0, y1 - y0)
        if dist < 10:
            raise RuntimeError(f"robot barely moved forward ({dist:.0f} mm): raise --speed or check the batteries")
        move_deg = math.degrees(math.atan2(y1 - y0, x1 - x0))
        yaw_offset = wrap_deg(move_deg - yaw0)
        _, _, ya = settled_pose(0.0)
        pump(0.3, "L")
        _, _, yb = settled_pose(0.8)
        dyaw = wrap_deg(yb - ya)
        if abs(dyaw) < 3:
            raise RuntimeError(f"robot barely turned ({dyaw:.1f} deg): raise --speed")
        cal = {"yaw_offset_deg": yaw_offset, "turn_sign": 1 if dyaw > 0 else -1}
        print(f"forward moved {dist:.0f} mm; heading offset {yaw_offset:.1f} deg; "
              f"L changed yaw by {dyaw:.1f} deg -> turn_sign {cal['turn_sign']}")
        (out_dir / "drive_cal.json").write_text(json.dumps(cal))
        return cal

    def finish(msg):
        print(msg)
        state["goal"] = None
        return "S"

    def drive_step(p, cal, tick):
        """Click-to-drive: every goal ends (reached, accepted at closest approach, cancelled, timed out)."""
        if p is not None and not inside(p):
            return finish("robot went too far outside the field: goal cancelled, robot stopped")
        ap_ = state["approach"]
        cmd, outcome = ap_.step(p, cal, tick, time.monotonic())
        if outcome == "reached":
            return finish(f"goal reached ({ap_.dist:.0f} mm)")
        if outcome == "timeout":
            return finish("goal NOT reached: timed out")
        return cmd

    print("q = quit, r = re-measure the field, s = save screenshots" + (", click on the map = drive there" + (", g = push the cube to the target" if args.push else "") + ", space = cancel" if robot else ""))
    try:
        cal = None
        if robot:
            cal_file = out_dir / "drive_cal.json"
            if args.skip_cal and cal_file.exists():
                cal = json.loads(cal_file.read_text())
                print("using saved calibration", cal)
            else:
                print("waiting for the field pose and robot tag 4 ...")
                while not state["quit"]:
                    if frame_step() is not None:
                        break
                if not state["quit"]:
                    cal = calibrate()
        tick = 0
        while not state["quit"]:
            frame_step()
            if not robot:
                continue
            tick += 1
            now = time.monotonic()
            if state["start_push"]:
                state["start_push"] = False
                if args.push:
                    state["goal"] = None
                    state["task"] = PushTask(ws.width_mm, ws.height_mm, pcfg, cal, now)
                    print("push task started")
            task = state["task"]
            if task is not None:
                by = state["poses"]
                robot.send(task.update(now, by.get(ROBOT_ID), by.get(6), by.get(7), by.get(5)))
                if task.finished and not getattr(task, "logged", False):
                    task.logged = True
                    log_path = out_dir / "push_log.csv"
                    new = not log_path.exists()
                    with open(log_path, "a", newline="") as f:
                        w = csv.writer(f)
                        if new:
                            w.writerow(["time", "result", "duration_s", "replans", "final_error_mm", "message"])
                        w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), task.result, f"{now - task.t0:.1f}",
                                    task.replans, "" if task.final_error_mm is None else f"{task.final_error_mm:.0f}", task.message])
            else:
                robot.send(drive_step(state["poses"].get(ROBOT_ID), cal, tick) if state["goal"] else "S")
    except RuntimeError as e:
        print("stopped:", e)
    finally:
        if robot:
            robot.close()
        cap.release()
        cv2.destroyAllWindows()
        if log_writer:
            log_file.close()


if __name__ == "__main__":
    main()
