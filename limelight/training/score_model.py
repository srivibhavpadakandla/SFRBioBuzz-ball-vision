"""Scores a model on hand-checked photos, so you only switch models when the new one is really better.

  python score_model.py data/test                        (the model on the robot now)
  python score_model.py data/test --model data/our_model (folder with the new .tflite and labels.txt)

The folder needs images/, labels/ and data.yaml (Roboflow's YOLO export). Use footage from a day or
field the model was NOT trained on, or the score will look better than the robot will do.
"""
import argparse
import ast
import re
from pathlib import Path

from PIL import Image

from detector import DEFAULT_MODEL, Detector


def read_names(data_yaml: Path):
    match = re.search(r"^names:\s*(\[.*?\])", data_yaml.read_text(), re.M | re.S)
    if not match:
        raise SystemExit(f"Couldn't find a names: [...] list in {data_yaml}")
    return [str(name).lower() for name in ast.literal_eval(match.group(1))]


def read_boxes(path: Path, names):
    boxes = []
    for line in path.read_text().splitlines() if path.exists() else []:
        cls, x, y, w, h = line.split()[:5]
        x, y, w, h = map(float, (x, y, w, h))
        boxes.append((names[int(cls)], (x - w / 2, y - h / 2, x + w / 2, y + h / 2)))
    return boxes


def overlap(a, b):
    width = min(a[2], b[2]) - max(a[0], b[0])
    height = min(a[3], b[3]) - max(a[1], b[1])
    if width <= 0 or height <= 0:
        return 0.0
    shared = width * height
    area = lambda r: (r[2] - r[0]) * (r[3] - r[1])
    return shared / (area(a) + area(b) - shared)


def count(truth, found, min_overlap):
    """Matches each detection, most confident first, to one real ball of the same class."""
    left = list(truth)
    correct = 0
    for _, box in sorted(found, key=lambda f: -f[0]):
        best = max(left, key=lambda t: overlap(t, box), default=None)
        if best is not None and overlap(best, box) >= min_overlap:
            left.remove(best)
            correct += 1
    return correct, len(found) - correct, len(left)


def main():
    args = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    args.add_argument("dataset", type=Path)
    args.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    args.add_argument("--confidence", type=float, default=0.45)
    args.add_argument("--overlap", type=float, default=0.5)
    args.add_argument("--crop-top", type=float, default=0.0, help="try a CROP_TOP value before putting it on the robot")
    args = args.parse_args()

    detector = Detector(args.model, args.crop_top)
    names = read_names(args.dataset / "data.yaml")
    photos = sorted(p for p in (args.dataset / "images").iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png"})
    totals = {label.lower(): [0, 0, 0] for label in detector.labels}
    for photo in photos:
        truth = read_boxes(args.dataset / "labels" / f"{photo.stem}.txt", names)
        found = detector.find(Image.open(photo), args.confidence)
        for label, total in totals.items():
            result = count([b for n, b in truth if n == label],
                           [(score, b) for n, score, b in found if n.lower() == label], args.overlap)
            for i, value in enumerate(result):
                total[i] += value

    print(f"{len(photos)} photos\n{'ball':<12}{'real':>6}{'found':>8}{'missed':>8}{'false':>8}{'precision':>11}{'recall':>8}")
    for label, (correct, false, missed) in totals.items():
        precision = f"{correct / (correct + false):.0%}" if correct + false else "-"
        recall = f"{correct / (correct + missed):.0%}" if correct + missed else "-"
        print(f"{label:<12}{correct + missed:>6}{correct:>8}{missed:>8}{false:>8}{precision:>11}{recall:>8}")


if __name__ == "__main__":
    main()
