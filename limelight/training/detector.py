"""Runs the robot's ball detector on a computer, the same way for labelling and for scoring."""
from pathlib import Path

import numpy as np
from ai_edge_litert.interpreter import Interpreter
from PIL import Image

DEFAULT_MODEL = Path(__file__).resolve().parents[2] / "TeamCode/src/main/assets/ball_model"
MOST_CROP = 0.5


class Detector:
    def __init__(self, folder=DEFAULT_MODEL, crop_top=0.0):
        """crop_top: part of the picture's top to leave out, like CROP_TOP in BallVisionConfig."""
        folder = Path(folder)
        models = list(folder.glob("*.tflite"))
        if len(models) != 1:
            raise SystemExit(f"Expected one .tflite file in {folder}, found {len(models)}")
        self.labels = (folder / "labels.txt").read_text().split()
        self._crop_top = min(max(crop_top, 0.0), MOST_CROP)
        self._net = Interpreter(model_path=str(models[0]))
        self._net.allocate_tensors()
        self._input = self._net.get_input_details()[0]
        if self._input["dtype"] != np.uint8:
            raise SystemExit("The robot needs the 8-bit model, and this one isn't 8-bit.")
        self._outputs = sort_outputs({d["name"]: d["index"] for d in self._net.get_output_details()})

    def find(self, image: Image.Image, min_confidence: float):
        """Returns [(label, confidence, (left, top, right, bottom))] with box edges from 0 to 1."""
        _, height, width, _ = self._input["shape"]
        image = image.convert("RGB")
        first_row = round(self._crop_top * image.height)
        cropped = first_row / image.height
        used = image.crop((0, first_row, image.width, image.height))
        pixels = np.asarray(used.resize((width, height), Image.BILINEAR), dtype=np.uint8)
        self._net.set_tensor(self._input["index"], pixels[None])
        self._net.invoke()
        boxes, scores, classes = (self._net.get_tensor(self._outputs[k])[0] for k in ("boxes", "scores", "classes"))
        found = []
        for (top, left, bottom, right), score, cls in zip(boxes, scores, classes):
            if score >= min_confidence and 0 <= int(cls) < len(self.labels):
                top, bottom = (cropped + edge * (1 - cropped) for edge in (top, bottom))
                box = tuple(float(min(max(v, 0.0), 1.0)) for v in (left, top, right, bottom))
                found.append((self.labels[int(cls)], float(score), box))
        return found


def sort_outputs(names):
    """Trained models name their outputs in one of two ways. Newer: ":1" scores, ":2" classes, ":3" boxes.
    Older: "...PostProcess" boxes, ":1" classes, ":2" scores. BallDetector.java reads them the same way."""
    def ending(text):
        found = [index for name, index in names.items() if name.endswith(text)]
        if len(found) != 1:
            raise SystemExit(f"Unexpected model outputs: {sorted(names)}")
        return found[0]
    if any("TFLite_Detection_PostProcess" in name for name in names):
        return {"boxes": ending("PostProcess"), "classes": ending(":1"), "scores": ending(":2")}
    return {"scores": ending(":1"), "classes": ending(":2"), "boxes": ending(":3")}
