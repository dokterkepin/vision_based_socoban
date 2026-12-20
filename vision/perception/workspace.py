"""Workspace detection and mapping with AprilTag 36h11 markers.

Field frame (same convention as the previous project):
  origin = center of tag 0, x axis = tag 0 -> tag 1, y axis = tag 0 -> tag 3, units mm.
  yaw = angle of the object's marker "up" direction, measured from +x toward +y, in degrees.

Mount every object marker so that the top edge of the printed tag points to the
object's front. The robot's heading is then the tag's up direction.

Object markers sit above the table (on top of the robot, a cylinder, ...). A plain
homography maps the table plane only, so an elevated tag would be shifted by parallax.
Instead the camera pose is estimated from the four field tags (solvePnP), and each
object's pixel ray is intersected with the plane at that object's marker height.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

VISION_DIR = Path(__file__).resolve().parents[1]      # the vision/ folder


def load_config(path=None):
    path = Path(path) if path else VISION_DIR / "config.json"
    with open(path) as f:
        cfg = json.load(f)
    cfg["_dir"] = str(path.parent)
    return cfg


def resolve(cfg, relative):
    p = Path(relative)
    return p if p.is_absolute() else Path(cfg["_dir"]) / p


@dataclass
class ObjectPose:
    marker_id: int
    name: str
    x_mm: float
    y_mm: float
    yaw_deg: float
    radius_mm: float
    color: tuple
    pixel: tuple          # marker center in the raw image (for drawing)


class MarkerDetector:
    """Works with OpenCV 4.6 (old aruco API) and 4.7+ (ArucoDetector)."""

    def __init__(self, family="DICT_APRILTAG_36h11"):
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family))
        if hasattr(cv2.aruco, "ArucoDetector"):
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detector = cv2.aruco.ArucoDetector(dictionary, params)
            self._old = None
        else:
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detector = None
            self._old = (dictionary, params)

    def detect(self, gray):
        """Returns {id: 4x2 corner array in raw pixels} (order: TL, TR, BR, BL of the tag)."""
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._old[0], parameters=self._old[1])
        result = {}
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                result[int(i)] = c.reshape(4, 2).astype(np.float64)
        return result


LOCK_FRAMES = 10   # consecutive frames with all 4 field tags before the field pose is frozen


class Workspace:
    def __init__(self, cfg):
        self.cfg = cfg
        calib = np.load(resolve(cfg, cfg["camera"]["calibration"]))
        self.K = calib["camera_matrix"].astype(np.float64)
        self.dist = calib["dist_coeffs"].astype(np.float64)
        self.calib_size = (int(calib["image_width"]), int(calib["image_height"]))

        field = cfg["field"]
        self.corner_ids = [int(i) for i in field["corner_ids"]]
        W, H = float(field["field_width_mm"]), float(field["field_height_mm"])
        self.width_mm, self.height_mm = W, H
        self.field_world = {
            self.corner_ids[0]: (0.0, 0.0),
            self.corner_ids[1]: (W, 0.0),
            self.corner_ids[2]: (W, H),
            self.corner_ids[3]: (0.0, H),
        }
        self.objects_cfg = {int(k): v for k, v in cfg["objects"].items()}
        self.detector = MarkerDetector(field["tag_family"])

        # camera pose in the field frame (set by update_field)
        self.R = None            # world -> camera rotation
        self.cam_center = None   # camera center in world coordinates
        self.up_sign = 1.0       # +1 if the camera is on the +z side of the table
        self.field_pixels = {}   # last seen raw pixel centers of the field tags
        self.field_status = "none"   # "live", "held" (last good pose reused), "locked", "none"
        self.lock_field = True       # after LOCK_FRAMES clean detections, freeze the field pose (the camera and field do not move)
        self.locked = False
        self._lock_buf = []

    # ---------- geometry ----------
    def undistort(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.undistortPoints(pts, self.K, self.dist, P=self.K).reshape(-1, 2)

    def update_field(self, markers):
        """Estimate the camera pose from the 4 field tags. Keeps the last pose if a tag is hidden."""
        if self.locked:
            self.field_status = "locked"
            return
        visible = [i for i in self.corner_ids if i in markers]
        for i in visible:
            self.field_pixels[i] = markers[i].mean(axis=0)
        if len(visible) < 4:
            self._lock_buf = []
            self.field_status = "held" if self.R is not None else "none"
            return
        self._lock_buf.append(np.array([markers[i].mean(axis=0) for i in self.corner_ids]))
        lock_now = self.lock_field and len(self._lock_buf) >= LOCK_FRAMES
        if lock_now:
            centers = np.mean(self._lock_buf, axis=0)      # average out the pixel noise before freezing
            self._lock_buf = []

        img = self.undistort(centers if lock_now else self._lock_buf[-1])
        obj = np.array([[*self.field_world[i], 0.0] for i in self.corner_ids], dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, None, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            self.field_status = "held" if self.R is not None else "none"
            return
        R, _ = cv2.Rodrigues(rvec)
        self.R = R
        self.cam_center = (-R.T @ tvec).reshape(3)
        self.up_sign = 1.0 if self.cam_center[2] > 0 else -1.0
        self.field_status = "locked" if lock_now else "live"
        self.locked = lock_now

    def unlock_field(self):
        """Forget the frozen field pose and measure it again (press r in track.py)."""
        self.locked = False
        self._lock_buf = []
        self.field_status = "held" if self.R is not None else "none"

    def pixel_to_field(self, uv_undistorted, height_mm=0.0):
        """Intersect the camera ray through an undistorted pixel with the plane at height_mm."""
        u, v = uv_undistorted
        ray_cam = np.linalg.solve(self.K, np.array([u, v, 1.0]))
        ray_world = self.R.T @ ray_cam
        z = self.up_sign * height_mm
        s = (z - self.cam_center[2]) / ray_world[2]
        p = self.cam_center + s * ray_world
        return float(p[0]), float(p[1])

    # ---------- objects ----------
    def object_poses(self, markers):
        poses = []
        if self.R is None:
            return poses
        for marker_id, corners in markers.items():
            if marker_id in self.corner_ids:
                continue
            ocfg = self.objects_cfg.get(marker_id, {"name": f"unknown{marker_id}",
                                                    "height_mm": 0.0, "radius_mm": 30.0,
                                                    "color": [128, 128, 128]})
            h = float(ocfg["height_mm"])
            ud = self.undistort(corners)
            field_corners = np.array([self.pixel_to_field(p, h) for p in ud])
            center = field_corners.mean(axis=0)
            top_mid = (field_corners[0] + field_corners[1]) / 2.0
            d = top_mid - center
            yaw = math.degrees(math.atan2(d[1], d[0]))
            poses.append(ObjectPose(marker_id, ocfg["name"], float(center[0]), float(center[1]),
                                    yaw, float(ocfg["radius_mm"]), tuple(ocfg["color"]),
                                    tuple(corners.mean(axis=0))))
        poses.sort(key=lambda p: p.marker_id)
        return poses

    def process(self, frame_bgr):
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY) if frame_bgr.ndim == 3 else frame_bgr
        markers = self.detector.detect(gray)
        self.update_field(markers)
        return markers, self.object_poses(markers)
