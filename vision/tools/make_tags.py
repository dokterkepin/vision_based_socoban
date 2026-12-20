"""Make a printable A4 PDF of AprilTag 36h11 markers at an exact size.

  python3 vision/tools/make_tags.py                      # IDs 4-7, 50 mm, names from config.json
  python3 vision/tools/make_tags.py --ids 4 5 --size-mm 60

Print at 100 % / "actual size" (no "fit to page"), then measure one tag with a ruler:
the black square must be exactly --size-mm wide.
"""

import argparse
import sys
from pathlib import Path

import cv2
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # find "perception"
from perception.workspace import VISION_DIR, load_config

DPI = 300
A4_PX = (2480, 3508)   # 210 x 297 mm at 300 dpi


def mm_to_px(mm):
    return int(round(mm / 25.4 * DPI))


def tag_image(marker_id, side_px):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, "generateImageMarker"):
        small = cv2.aruco.generateImageMarker(dictionary, marker_id, 8)
    else:
        small = cv2.aruco.drawMarker(dictionary, marker_id, 8)
    return cv2.resize(small, (side_px, side_px), interpolation=cv2.INTER_NEAREST)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ids", type=int, nargs="+", default=[4, 5, 6, 7])
    ap.add_argument("--size-mm", type=float, default=50.0)
    ap.add_argument("--out", default=str(VISION_DIR / "calibration" / "object_tags.pdf"))
    args = ap.parse_args()

    names = {int(k): v["name"] for k, v in load_config()["objects"].items()}
    side = mm_to_px(args.size_mm)
    quiet = mm_to_px(10)                       # white margin around each tag
    cell_w, cell_h = side + 2 * quiet, side + 2 * quiet + mm_to_px(12)
    cols = max(1, (A4_PX[0] - mm_to_px(20)) // cell_w)

    page = Image.new("L", A4_PX, 255)
    draw = ImageDraw.Draw(page)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 40)
    except OSError:
        font = ImageFont.load_default()

    for k, marker_id in enumerate(args.ids):
        r, c = divmod(k, cols)
        x0, y0 = mm_to_px(10) + c * cell_w, mm_to_px(10) + r * cell_h
        if y0 + cell_h > A4_PX[1]:
            raise SystemExit("too many tags for one page; use fewer ids or a smaller size")
        draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + cell_h - 1], outline=180, width=2)   # cut line
        page.paste(Image.fromarray(tag_image(marker_id, side)), (x0 + quiet, y0 + quiet))
        label = f"ID {marker_id} {names.get(marker_id, '')}  {args.size_mm:g} mm   ^ front"
        draw.text((x0 + quiet, y0 + quiet + side + mm_to_px(3)), label, fill=0, font=font)

    page.save(args.out, "PDF", resolution=DPI)
    print(f"wrote {args.out}  (print at 100 %, tag side = {args.size_mm:g} mm)")


if __name__ == "__main__":
    main()
