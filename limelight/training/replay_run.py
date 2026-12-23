"""Draws what the robot saw and did in one run, from the log it saved.

  python replay_run.py data/robot/<time>/logs/autoRED_1765650000000.csv

Saves a map of the field next to the log and prints a summary. pull_from_robot.sh gets the logs.
"""
import argparse
import csv
import re
import statistics
from collections import Counter
from pathlib import Path

from PIL import Image, ImageDraw

FIELD = 141.5  # inches
SCALE = 5      # pixels per inch
MARGIN = 30
COLUMNS = ["seconds", "event", "x", "y", "detail"]
SIGHTING = re.compile(r"; (-?[\d.]+) (-?[\d.]+) \(")
MODEL_TIME = re.compile(r"^([\d.]+) ms")
PHOTO = re.compile(r"\[photo (\d+)\]")
# event: (colour, what its x, y mean)
MARKS = {
    "target": ((30, 110, 220), "chose this ball"),
    "retarget": ((120, 170, 235), "ball had moved"),
    "picked up": ((30, 160, 70), "picked up"),
    "retry": ((235, 140, 20), "second try"),
    "missed": ((215, 40, 40), "gave up on it"),
    "no path": ((150, 60, 190), "no way to reach it"),
    "assist": ((30, 110, 220), "teleop: turned toward it"),
    "drive to ball": ((30, 110, 220), "teleop: drove to it"),
}


def read(path: Path):
    with open(path, newline="") as file:
        reader = csv.DictReader(file)
        if reader.fieldnames != COLUMNS:
            raise SystemExit(f"{path} isn't a ball vision log (expected columns {', '.join(COLUMNS)})")
        rows = [dict(row, seconds=float(row["seconds"]), x=float(row["x"]), y=float(row["y"])) for row in reader]
    if not rows:
        raise SystemExit(f"{path} has no events in it")
    return rows


def spot(x, y):
    return MARGIN + x * SCALE, MARGIN + (FIELD - y) * SCALE


def draw(rows):
    side = int(FIELD * SCALE) + 2 * MARGIN
    used = [event for event in MARKS if any(row["event"] == event for row in rows)]
    image = Image.new("RGB", (side, side + 22 * (len(used) + 3)), "white")
    pen = ImageDraw.Draw(image)
    pen.rectangle([spot(0, FIELD), spot(FIELD, 0)], outline=(60, 60, 60), width=2)
    pen.line([spot(FIELD / 2, 0), spot(FIELD / 2, FIELD)], fill=(190, 190, 190), width=1)

    for row in rows:  # every ball the camera reported, as faint dots
        for x, y in SIGHTING.findall(row["detail"]) if row["event"] == "seen" else []:
            cx, cy = spot(float(x), float(y))
            pen.ellipse([cx - 2, cy - 2, cx + 2, cy + 2], fill=(240, 200, 40))
    track = [spot(row["x"], row["y"]) for row in rows if row["event"] == "seen"]
    if len(track) > 1:
        pen.line(track, fill=(140, 140, 150), width=2)

    order = 0
    for row in rows:
        if row["event"] not in MARKS:
            continue
        colour = MARKS[row["event"]][0]
        cx, cy = spot(row["x"], row["y"])
        if row["event"] in ("missed", "no path"):
            pen.line([cx - 7, cy - 7, cx + 7, cy + 7], fill=colour, width=3)
            pen.line([cx - 7, cy + 7, cx + 7, cy - 7], fill=colour, width=3)
        elif row["event"] == "picked up":
            pen.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=colour)
        else:
            pen.ellipse([cx - 9, cy - 9, cx + 9, cy + 9], outline=colour, width=2)
        if row["event"] == "target":
            order += 1
            pen.text((cx + 11, cy - 6), str(order), fill=colour)

    y = side
    for text, colour in [("grey line: where the robot was while looking", (140, 140, 150)),
                         ("yellow dots: every ball the camera reported", (190, 150, 0)),
                         *((f"{event}: {MARKS[event][1]}", MARKS[event][0]) for event in used)]:
        pen.text((MARGIN, y), text, fill=colour)
        y += 22
    return image


def summary(rows):
    counts = Counter(row["event"] for row in rows)
    times = [float(m.group(1)) for row in rows if row["event"] == "seen" for m in [MODEL_TIME.match(row["detail"])] if m]
    lines = [f"Run lasted {rows[-1]['seconds']:.1f} s with {counts['seen']} pictures"
             + (f", the model took {statistics.median(times):.0f} ms on a typical one" if times else "")]
    others = ", ".join(f"{event}: {count}" for event, count in counts.most_common() if event != "seen")
    lines.append(others or "Nothing happened besides looking")
    for row in rows:
        if row["event"] not in MARKS and row["event"] != "seen":
            lines.append(f"  {row['seconds']:5.1f} s  {row['event']}: {row['detail']}")
        for number in PHOTO.findall(row["detail"]):
            lines.append(f"  {row['seconds']:5.1f} s  photo {number} was saved for: {row['event']}")
    return "\n".join(lines)


def main():
    args = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    args.add_argument("log", type=Path)
    args.add_argument("--out", type=Path, help="where to save the map (default: next to the log)")
    args = args.parse_args()
    if not args.log.is_file():
        raise SystemExit(f"Can't find {args.log}")
    rows = read(args.log)
    out = args.out or args.log.with_suffix(".png")
    draw(rows).save(out)
    print(summary(rows))
    print(f"Map saved to {out}")


if __name__ == "__main__":
    main()
