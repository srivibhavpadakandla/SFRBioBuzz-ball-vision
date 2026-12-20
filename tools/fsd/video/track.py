#!/usr/bin/env python3
"""Turns a match video into where every robot and ball was, in field inches.

    python3 track.py VIDEO --ref REF.png --corners "x,y x,y x,y x,y" --out tracks.csv

REF.png is one wide frame of that event's camera and --corners are the floor corners in it,
in this order: near-left (field 0,0), near-right (141.5,0), far-right (141.5,141.5),
far-left (0,141.5); near is the audience/camera side and red is on the left, as in the
Pedro field frame. Every frame is matched to REF (the stream camera zooms and pans), warped to
a top-down view, compared with the empty field, and the robots found are followed over time.

Output rows: t, kind (robot/ball), id, x, y, alliance (red/blue/?), all in field inches.
"""
import argparse
import csv
import math

import cv2
import numpy as np

FIELD = 141.5
PX_PER_IN = 2.0
SIZE = int(FIELD * PX_PER_IN)
WIDTH = 854
MIN_INLIERS = 40
ROBOT_AREA_IN2 = (120, 900)       # a robot's blob in the top-down view, square inches
ROBOT_DEPTH_IN = 9.0              # tall robots smear away from the camera: use the near edge
EDGE_IN = 5.0                     # ignore the walls, where people lean over
MAX_JUMP_IN = 30.0                # a robot cannot move further than this between samples
FIELD_CORNERS = np.float32([[0, 0], [FIELD, 0], [FIELD, FIELD], [0, FIELD]])


def to_topdown():
    """Field inches to top-down pixels: x right, y up (row 0 is the far wall)."""
    s = PX_PER_IN
    return np.float64([[s, 0, 0], [0, -s, SIZE], [0, 0, 1]])


class Registrar:
    def __init__(self, ref, corners):
        self.orb = cv2.ORB_create(3000)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        g = cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY)
        mask = np.full(g.shape, 255, np.uint8)
        mask[int(g.shape[0] * 0.76):] = 0  # the score bar changes every frame
        self.kp, self.des = self.orb.detectAndCompute(g, mask)
        ref_to_field = cv2.getPerspectiveTransform(np.float32(corners), FIELD_CORNERS)
        self.ref_to_top = to_topdown() @ ref_to_field

    def frame_to_top(self, frame):
        g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        mask = np.full(g.shape, 255, np.uint8)
        mask[int(g.shape[0] * 0.76):] = 0
        kp, des = self.orb.detectAndCompute(g, mask)
        if des is None or len(kp) < MIN_INLIERS:
            return None
        pairs = self.matcher.knnMatch(des, self.des, k=2)
        good = [m for m, n in (p for p in pairs if len(p) == 2) if m.distance < 0.75 * n.distance]
        if len(good) < MIN_INLIERS:
            return None
        src = np.float32([kp[m.queryIdx].pt for m in good])
        dst = np.float32([self.kp[m.trainIdx].pt for m in good])
        h, inl = cv2.findHomography(src, dst, cv2.RANSAC, 3.0)
        if h is None or inl.sum() < MIN_INLIERS:
            return None
        return self.ref_to_top @ h


def blobs(top, background, field_mask):
    diff = cv2.absdiff(top, background).max(axis=2)
    fg = ((diff > 38) & (field_mask > 0)).astype(np.uint8) * 255
    fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    n, lab, stats, cent = cv2.connectedComponentsWithStats(fg)
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    out = []
    lo, hi = (a * PX_PER_IN ** 2 for a in ROBOT_AREA_IN2)
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if not lo <= area <= hi:
            continue
        near_row = y + h - 1  # the bottom of the top-down image is the near (camera) side
        fx = cent[i][0] / PX_PER_IN
        fy = (SIZE - near_row) / PX_PER_IN + ROBOT_DEPTH_IN
        sel = lab == i
        hue, sat, val = hsv[..., 0][sel], hsv[..., 1][sel], hsv[..., 2][sel]
        strong = (sat > 120) & (val > 70)
        red = np.sum(strong & ((hue < 8) | (hue > 170)))
        blue = np.sum(strong & (hue > 100) & (hue < 130))
        alliance = "red" if red > 1.5 * blue and red > 25 else "blue" if blue > 1.5 * red and blue > 25 else "?"
        out.append((fx, fy, alliance))
    return out


def balls(top, field_mask):
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, (20, 110, 120), (35, 255, 255)) & field_mask
    n, _, stats, cent = cv2.connectedComponentsWithStats(yellow)
    return [(c[0] / PX_PER_IN, (SIZE - c[1]) / PX_PER_IN) for c, s in zip(cent[1:], stats[1:])
            if 6 <= s[4] <= 60]


class Tracker:
    def __init__(self):
        self.tracks = {}   # id -> [x, y, alliance votes, last t]
        self.next_id = 0

    def update(self, t, found):
        out, used = [], set()
        for tid, (x, y, votes, last) in sorted(self.tracks.items()):
            if t - last > 3.0:
                continue
            best, bd = None, MAX_JUMP_IN
            for k, (fx, fy, al) in enumerate(found):
                d = math.hypot(fx - x, fy - y)
                if k not in used and d < bd:
                    best, bd = k, d
            if best is not None:
                used.add(best)
                fx, fy, al = found[best]
                votes[al] = votes.get(al, 0) + 1
                self.tracks[tid] = [fx, fy, votes, t]
        for k, (fx, fy, al) in enumerate(found):
            if k not in used and len([1 for v in self.tracks.values() if t - v[3] <= 3.0]) < 4:
                self.tracks[self.next_id] = [fx, fy, {al: 1}, t]
                self.next_id += 1
        for tid, (x, y, votes, last) in self.tracks.items():
            if last == t:
                known = {k: v for k, v in votes.items() if k != "?"}
                out.append((tid, x, y, max(known, key=known.get) if known else "?"))
        return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("video")
    p.add_argument("--ref", required=True)
    p.add_argument("--corners", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--fps", type=float, default=5)
    p.add_argument("--start", type=float, default=0)
    p.add_argument("--end", type=float, default=1e9)
    p.add_argument("--debug", help="write a few top-down frames with detections here")
    a = p.parse_args()
    corners = [tuple(map(float, c.split(","))) for c in a.corners.split()]
    ref = cv2.resize(cv2.imread(a.ref), (WIDTH, int(WIDTH * 9 / 16)))
    reg = Registrar(ref, corners)
    field_mask = np.zeros((SIZE, SIZE), np.uint8)
    e = int(EDGE_IN * PX_PER_IN)
    field_mask[e:SIZE - e, e:SIZE - e] = 255

    cap = cv2.VideoCapture(a.video)
    frames, t = [], a.start
    while t < a.end:
        cap.set(cv2.CAP_PROP_POS_MSEC, t * 1000)
        ok, f = cap.read()
        if not ok:
            break
        f = cv2.resize(f, (WIDTH, int(WIDTH * 9 / 16)))
        h = reg.frame_to_top(f)
        if h is not None:
            frames.append((t, cv2.warpPerspective(f, h, (SIZE, SIZE))))
        t += 1 / a.fps
    if len(frames) < 10:
        raise SystemExit(f"only {len(frames)} frames matched the reference view: wrong --ref?")
    sample = [f for _, f in frames[:: max(1, len(frames) // 60)]]
    background = np.median(np.stack(sample), axis=0).astype(np.uint8)
    tracker = Tracker()
    rows, dbg = [], []
    for t, top in frames:
        found = blobs(top, background, field_mask)
        for tid, x, y, al in tracker.update(t, found):
            rows.append([f"{t:.2f}", "robot", tid, f"{x:.1f}", f"{y:.1f}", al])
        for k, (x, y) in enumerate(balls(top, field_mask)):
            rows.append([f"{t:.2f}", "ball", k, f"{x:.1f}", f"{y:.1f}", ""])
        if a.debug and len(dbg) < 8 and int(t * a.fps) % int(15 * a.fps) == 0:
            vis = top.copy()
            for fx, fy, al in found:
                c = (0, 0, 255) if al == "red" else (255, 0, 0) if al == "blue" else (0, 255, 0)
                cv2.circle(vis, (int(fx * PX_PER_IN), int(SIZE - fy * PX_PER_IN)), 18, c, 2)
            cv2.putText(vis, f"{t:.0f}s", (4, 14), 0, 0.45, (255, 255, 255), 1)
            dbg.append(vis)
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "kind", "id", "x", "y", "alliance"])
        w.writerows(rows)
    print(f"{len(frames)} frames matched, {sum(r[1] == 'robot' for r in rows)} robot sightings -> {a.out}")
    if dbg:
        while len(dbg) % 4:
            dbg.append(np.zeros_like(dbg[0]))
        cv2.imwrite(a.debug, np.vstack([np.hstack(dbg[i:i + 4]) for i in range(0, len(dbg), 4)]))


if __name__ == "__main__":
    main()
