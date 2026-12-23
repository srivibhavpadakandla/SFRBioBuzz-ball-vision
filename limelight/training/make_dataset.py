"""Turns real robot footage into a training set.

Takes videos or photos, keeps frames that differ from each other, and draws first-guess boxes with
the current model. You then fix the boxes by hand in Roboflow. Fixing them is what teaches the model
something new: training on its own unchecked guesses only repeats its mistakes.

  pip install ai-edge-litert numpy pillow        (and install ffmpeg)
  python make_dataset.py match1.mp4 photos/ --out data/week1

Footage should come from the camera on the robot: press A in "Ball Vision Test" to save photos.
Phone video from the stands is a different view, with much smaller balls, and helps far less.
"""
import argparse
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image

from detector import DEFAULT_MODEL, Detector

VIDEO_TYPES = {".mp4", ".mov", ".avi", ".mkv", ".mjpeg"}
PHOTO_TYPES = {".jpg", ".jpeg", ".png"}
SAME_FRAME_DIFFERENCE = 3.0  # average brightness change, out of 255


def frames_from(source: Path, fps: float, temp: Path):
    if source.is_dir():
        yield from sorted(p for p in source.rglob("*") if p.suffix.lower() in PHOTO_TYPES)
    elif source.suffix.lower() in PHOTO_TYPES:
        yield source
    elif source.suffix.lower() in VIDEO_TYPES:
        folder = Path(tempfile.mkdtemp(dir=temp))
        subprocess.run(["ffmpeg", "-loglevel", "error", "-i", str(source), "-vf", f"fps={fps}",
                        "-q:v", "2", str(folder / "%05d.jpg")], check=True)
        yield from sorted(folder.glob("*.jpg"))
    else:
        raise SystemExit(f"Not a video, photo or folder: {source}")


def yolo_line(class_id, box):
    left, top, right, bottom = box
    return f"{class_id} {(left + right) / 2:.6f} {(top + bottom) / 2:.6f} {right - left:.6f} {bottom - top:.6f}"


def main():
    args = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    args.add_argument("sources", nargs="+", type=Path)
    args.add_argument("--out", type=Path, required=True)
    args.add_argument("--fps", type=float, default=2, help="frames to take per second of video")
    args.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    args.add_argument("--confidence", type=float, default=0.3, help="low, since deleting boxes is quicker than drawing them")
    args = args.parse_args()

    detector = Detector(args.model)
    images, labels = args.out / "images", args.out / "labels"
    if images.exists():
        raise SystemExit(f"{args.out} already has a dataset. Pick a new --out so corrected labels aren't overwritten.")
    images.mkdir(parents=True)
    labels.mkdir()

    kept = skipped = boxes = 0
    with tempfile.TemporaryDirectory() as temp:
        for number, source in enumerate(args.sources):
            previous = None
            for path in frames_from(source, args.fps, Path(temp)):
                image = Image.open(path).convert("RGB")
                small = np.asarray(image.convert("L").resize((32, 32)), dtype=float)
                if previous is not None and np.abs(small - previous).mean() < SAME_FRAME_DIFFERENCE:
                    skipped += 1
                    continue
                previous = small
                found = detector.find(image, args.confidence)
                name = f"{number:02d}_{source.stem}_{path.stem}"
                shutil.copy(path, images / f"{name}{path.suffix.lower()}")  # exact copy, re-saving blurs small balls
                (labels / f"{name}.txt").write_text(
                    "".join(yolo_line(detector.labels.index(label), box) + "\n" for label, _, box in found))
                kept += 1
                boxes += len(found)

    (args.out / "data.yaml").write_text(
        f"train: images\nval: images\nnc: {len(detector.labels)}\nnames: {detector.labels}\n")
    print(f"Kept {kept} frames, skipped {skipped} near-duplicates, drew {boxes} first-guess boxes in {args.out}")


if __name__ == "__main__":
    main()
