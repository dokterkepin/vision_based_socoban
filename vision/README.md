# Vision: robot detection and workspace mapping

Same camera (Logitech C920, 1920x1080) and same ChArUco intrinsics as the previous
project (`calibration/c920_charuco_calibration.npz`), so no recalibration is needed as
long as the resolution stays 1920x1080. All markers are AprilTag 36h11.

## Setup
1. **Field tags 0-3** (`calibration/field_tags_0-3.pdf`, same as last project): place them
   at the four corners of the workspace: 0 = origin, 1 = along +x, 2 = opposite corner,
   3 = along +y.
2. Measure the tag-**center**-to-tag-center distances 0->1 and 0->3 and put them in
   `config.json` as `field_width_mm` and `field_height_mm`.
3. **Object tags**: `python3 make_tags.py` writes `calibration/object_tags.pdf`
   (IDs 4 robot, 5 pocketbot, 6 cylinder, 7 target, 50 mm). Print at 100 %, check
   one tag with a ruler is 50 mm.
4. Stick the robot tag flat on top of the robot, centered, with the "^ front" side
   toward the robot's front.
5. Measure each tag's height above the table and set `height_mm` in `config.json`.
   This matters: with the camera ~65 cm high, ignoring a 10 cm height shifts the
   position by about 2 cm (see the self-test output).

## Run
    python3 track.py                    # live camera + map windows
    python3 track.py --log run1.csv     # also log poses to output/run1.csv
    python3 selftest.py                 # offline check, no camera needed

Keys in the live view: `q` quit, `s` save screenshots to `output/`.

## How positions are computed
The camera pose is estimated from the four field tags every frame (`solvePnP`, keeps
the last good pose if a field tag is briefly hidden, shown as `field: held`). Each object
tag's pixel ray is intersected with the plane at that tag's height, which removes the
parallax error a plain table homography would have for elevated markers.
Frame: origin at tag 0, x toward tag 1, y toward tag 3, mm; yaw from +x toward +y.
