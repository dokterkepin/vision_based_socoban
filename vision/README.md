# Vision-based Sokoban

A global camera (Logitech C920, 1920x1080) tracks AprilTag markers (36h11) and drives the
robot over USB serial. The robot pushes a cube (tag 6) to a target (tag 7). Run everything
from this folder (`vision/`).

## Run
    python3 track.py                         # camera + map windows only
    python3 track.py --drive                 # click on the map: the robot drives there
    python3 track.py --push                  # press g: push the cube to the target

Keys: `g` start the push, space cancel, `r` re-measure the field (after moving the camera
or the field), `q` quit (stops the robot).
Useful options: `--speed`, `--port`, `--scale` (window size, default 0.18; try 0.3 or 0.5).

## Evaluation data (collected automatically)
While `python3 track.py --push` runs, every push attempt is recorded in `results/`:
- `runs.csv`: one row per attempt (success/failure, duration, replans and their causes, final
  distance to the target, start positions, how often each tag was detected during the run).
- `detection.csv`: detection rate and position spread of each tag per program session.
- `runs/`: a map and a camera picture when the route was planned and when the push ended.

Press `g` for each attempt; space cancels (recorded as cancelled, left out of the charts).
After the runs: `python3 tools/make_charts.py` writes the charts and `summary.txt` to `results/charts/`.
Vary the cube start (centre, near an edge, near a corner) and run some attempts with the Pocketbot on the field.

## When the camera or field moves
No calibration file to run. The camera lens calibration (`calibration/c920_charuco_calibration.npz`)
stays valid at 1920x1080. The camera *position* is measured from the four field tags (0-3)
when the program starts and then frozen; press `r` after moving the camera.
If you move the field tags, also update `field_width_mm` / `field_height_mm` in `config.json`.

## Layout
    track.py            main program (camera, windows, keys, serial, push task)
    config.json         camera, field size, tag heights, planner settings
    perception/         workspace.py: tag detection, field pose, pixel -> field mm
    control/            controller.py (drive to a point), planner.py (push planner),
                        robot.py (serial link to the Arduino)
    evaluation/         recorder.py: collects the run data while the push task runs
    tools/              make_charts.py (charts for the report), sim_push.py (offline push simulator), make_tags.py (printable
                        tags), selftest.py (offline geometry check)
    calibration/        camera calibration file and printable tag PDFs

Frame: origin at tag 0, x toward tag 1, y toward tag 3, millimetres; yaw from +x toward +y.
Firmware for the Arduino is in `../src/main.cpp` (PlatformIO).

## Other commands
    python3 tools/sim_push.py -n 200 --pocketbot 0.5      # test the planner without hardware
    python3 tools/make_tags.py                            # print object tags
