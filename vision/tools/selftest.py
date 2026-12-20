"""Offline check of workspace.py without a camera.

Renders a synthetic camera image (real C920 intrinsics, no lens distortion) of the four
field tags on the table and object tags at known heights, positions and headings, then
runs the detector and compares. Tests the camera above both sides of the field frame
(the y axis can point up or down in the image depending on how the tags are laid out).

  python3 vision/tools/selftest.py          # prints errors, writes vision/output/selftest_*.png
"""

import math
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # find "perception"
from perception.workspace import VISION_DIR, Workspace, load_config

TAG_MM = 50.0
TRUTH = [  # id, x, y, yaw_deg (object height comes from config.json)
    (4, 300.0, 150.0, 30.0),
    (5, 550.0, 250.0, -120.0),
    (6, 150.0, 280.0, 90.0),
    (7, 620.0, 90.0, 180.0),
]


def look_at(cam_pos, target, up_hint):
    z = target - cam_pos
    z /= np.linalg.norm(z)
    x = np.cross(z, up_hint)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.vstack([x, y, z])            # world -> camera
    t = -R @ cam_pos
    return R, t


def tag_corners_3d(center, yaw_deg, normal):
    u = np.array([math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)), 0.0])
    r = np.cross(u, normal)
    h = TAG_MM / 2
    return np.array([center + h * (-r + u), center + h * (r + u),
                     center + h * (r - u), center + h * (-r - u)])


def render(K, R, t, tags, size):
    w, h = size
    img = np.full((h, w), 200, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for marker_id, corners3d in tags:
        draw = cv2.aruco.generateImageMarker if hasattr(cv2.aruco, "generateImageMarker") else cv2.aruco.drawMarker
        tag = cv2.resize(draw(dictionary, marker_id, 8), (400, 400), interpolation=cv2.INTER_NEAREST)
        pad = 100                         # white quiet zone (2 cells) around the tag
        tag = cv2.copyMakeBorder(tag, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        src = np.float32([[pad, pad], [pad + 400, pad], [pad + 400, pad + 400], [pad, pad + 400]])
        dst, _ = cv2.projectPoints(corners3d, cv2.Rodrigues(R)[0], t, K, None)
        M = cv2.getPerspectiveTransform(src, dst.reshape(4, 2).astype(np.float32))
        warped = cv2.warpPerspective(tag, M, (w, h), flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.full(tag.shape, 255, np.uint8), M, (w, h)) > 0
        img[mask] = warped[mask]
    img = cv2.GaussianBlur(img, (3, 3), 0)
    noise = np.random.default_rng(0).normal(0, 3, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)


def run_case(name, cam_side):
    cfg = load_config()
    W, H = cfg["field"]["field_width_mm"], cfg["field"]["field_height_mm"]
    calib = np.load(VISION_DIR / cfg["camera"]["calibration"])
    K = calib["camera_matrix"]
    size = (int(calib["image_width"]), int(calib["image_height"]))

    # calibration copy with zero distortion, because the synthetic image has none
    tmp = Path(tempfile.mkdtemp()) / "calib.npz"
    np.savez(tmp, camera_matrix=K, dist_coeffs=np.zeros((1, 5)),
             image_width=size[0], image_height=size[1])
    cfg["camera"]["calibration"] = str(tmp)

    normal = np.array([0.0, 0.0, cam_side])
    cam_pos = np.array([W / 2 + 40, H / 2 - 60, cam_side * 650.0])
    R, t = look_at(cam_pos, np.array([W / 2, H / 2, 0.0]), np.array([0.0, -cam_side, 0.0]))

    tags = []
    for i, (x, y) in zip(cfg["field"]["corner_ids"], [(0, 0), (W, 0), (W, H), (0, H)]):
        tags.append((i, tag_corners_3d(np.array([x, y, 0.0]), 90.0, normal)))
    for marker_id, x, y, yaw in TRUTH:
        z = cam_side * cfg["objects"][str(marker_id)]["height_mm"]
        tags.append((marker_id, tag_corners_3d(np.array([x, y, z]), yaw, normal)))

    img = render(K, R, t.reshape(3), tags, size)
    cv2.imwrite(str(VISION_DIR / "output" / f"selftest_{name}.png"), img)

    ws = Workspace(cfg)
    markers, poses = ws.process(img)
    print(f"\n[{name}] field: {ws.field_status}, detected ids: {sorted(markers)}")
    ok = ws.field_status in ("live", "locked")
    found = {p.marker_id: p for p in poses}
    for marker_id, x, y, yaw in TRUTH:
        p = found.get(marker_id)
        if p is None:
            print(f"  id {marker_id}: NOT DETECTED")
            ok = False
            continue
        pos_err = math.hypot(p.x_mm - x, p.y_mm - y)
        yaw_err = abs((p.yaw_deg - yaw + 180) % 360 - 180)
        # what a table-plane homography (height ignored) would report, for comparison
        ud = ws.undistort(markers[marker_id]).mean(axis=0)
        flat = ws.pixel_to_field(ud, 0.0)
        flat_err = math.hypot(flat[0] - x, flat[1] - y)
        print(f"  id {marker_id} {p.name:9s} truth ({x:.0f},{y:.0f},{yaw:.0f}) "
              f"got ({p.x_mm:.1f},{p.y_mm:.1f},{p.yaw_deg:.1f})  "
              f"pos err {pos_err:.1f} mm, yaw err {yaw_err:.1f} deg  "
              f"[height ignored: {flat_err:.1f} mm]")
        ok &= pos_err < 3.0 and yaw_err < 2.0
    return ok


if __name__ == "__main__":
    (VISION_DIR / "output").mkdir(exist_ok=True)
    results = [run_case("camera_plus_z", +1.0), run_case("camera_minus_z", -1.0)]
    print("\nSELFTEST", "PASSED" if all(results) else "FAILED")
