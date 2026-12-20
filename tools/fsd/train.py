#!/usr/bin/env python3
"""Train, check and test the self-driving network from the robot's drive logs.

The robot writes a CSV for every teleop to /sdcard/FIRST/fsd_logs. Copy them off with
    adb pull /sdcard/FIRST/fsd_logs logs
then:
    python3 train.py train logs/*.csv --out model.txt     # learn from the drivers
    python3 train.py eval model.txt logs/*.csv            # how close it gets on any logs
    python3 train.py synth fake_logs --matches 20          # made-up logs, to test this script
and put the model on the robot with
    adb push model.txt /sdcard/FIRST/fsd/model.txt

Needs numpy (pip install numpy). The network learns, from DRIVER rows only, where the driver
was 1 s later, which way they turned, and whether they ran the intake, shot or lowered the
flower ramp. The layout of
the columns must match Features.java on the robot (VERSION below).
"""
import argparse
import csv
import math
import sys

import numpy as np

VERSION = 2            # Features.VERSION
SIZE = 37              # Features.SIZE
FIELD_IN = 141.5       # Features.FIELD_IN
MOVE_SCALE_IN = 36.0   # DriveAction.MOVE_SCALE_IN
HORIZON_S = 1.0        # DriveAction.HORIZON_S
MAX_GAP_S = 0.3        # a label more than this past the horizon is a gap in the log: skip it
HIDDEN = (64, 64)


def load(path):
    """One log: times, modes, features and the driver's buttons, as numpy arrays."""
    t, mode, feats, buttons = [], [], [], []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            if int(row["version"]) != VERSION:
                raise SystemExit(f"{path}: features v{row['version']}, this script reads v{VERSION}")
            t.append(float(row["t"]))
            mode.append(row["mode"])
            feats.append([float(row[f"f{i}"]) for i in range(SIZE)])
            buttons.append([float(row["intake"]), float(row["shoot"]), float(row["ramp"])])
    return np.array(t), np.array(mode), np.array(feats).reshape(-1, SIZE), np.array(buttons).reshape(-1, 3)


def heading(feats):
    return np.arctan2(feats[:, 2], feats[:, 3])


def labels(t, mode, feats, buttons):
    """Inputs and targets for the DRIVER rows that have a row 1 s later."""
    later = np.searchsorted(t, t + HORIZON_S)
    ok = (mode == "DRIVER") & (later < len(t))
    later = np.minimum(later, len(t) - 1)
    ok &= (t[later] - t) <= HORIZON_S + MAX_GAP_S
    i, j = np.nonzero(ok)[0], later[ok]
    move = (feats[j, :2] - feats[i, :2]) * FIELD_IN / MOVE_SCALE_IN
    turn = np.angle(np.exp(1j * (heading(feats[j]) - heading(feats[i])))) / math.pi
    y = np.column_stack([move, turn, buttons[i]])
    return feats[i], y


def dataset(paths):
    xs, ys, groups = [], [], []
    for k, p in enumerate(paths):
        x, y = labels(*load(p))
        xs.append(x)
        ys.append(y)
        groups.append(np.full(len(x), k))
    if not xs or sum(len(x) for x in xs) == 0:
        raise SystemExit("no DRIVER rows with a row 1 s later: drive more and log again")
    return np.concatenate(xs), np.concatenate(ys), np.concatenate(groups)


class Mlp:
    def __init__(self, sizes, rng):
        self.w = [rng.normal(0, math.sqrt(2.0 / a), (b, a)) for a, b in zip(sizes, sizes[1:])]
        self.b = [np.zeros(b) for b in sizes[1:]]

    def forward(self, x):
        # Some numpy builds on macOS warn about overflow in matmul on finite numbers: ignore
        # the warning, and check the result for real overflow in check_finite instead.
        with np.errstate(all="ignore"):
            return self._forward(x)

    def _forward(self, x):
        acts = [x]
        for k, (w, b) in enumerate(zip(self.w, self.b)):
            z = acts[-1] @ w.T + b
            acts.append(np.maximum(z, 0) if k < len(self.w) - 1 else z)
        return acts

    def run(self, x):
        return self.forward(x)[-1]

    def check_finite(self):
        if not all(np.all(np.isfinite(p)) for p in self.w + self.b):
            raise SystemExit("training blew up (weights are not finite): try a smaller --lr")

    def save(self, path):
        self.check_finite()
        with open(path, "w") as f:
            f.write(f"fsd-mlp 1 {VERSION} {SIZE} {len(self.w)}\n")
            for w, b in zip(self.w, self.b):
                f.write(f"{w.shape[0]} {w.shape[1]}\n")
                f.write(" ".join(f"{v:.7g}" for v in w.ravel()) + "\n")
                f.write(" ".join(f"{v:.7g}" for v in b) + "\n")

    @staticmethod
    def read(path):
        nums = open(path).read().split()
        if nums[0] != "fsd-mlp" or int(nums[2]) != VERSION:
            raise SystemExit(f"{path} is not an fsd-mlp v{VERSION} model")
        k, layers = 5, int(nums[4])
        m = Mlp.__new__(Mlp)
        m.w, m.b = [], []
        for _ in range(layers):
            r, c = int(nums[k]), int(nums[k + 1])
            k += 2
            m.w.append(np.array(nums[k:k + r * c], float).reshape(r, c))
            k += r * c
            m.b.append(np.array(nums[k:k + r], float))
            k += r
        return m


def sigmoid(z):
    return 1 / (1 + np.exp(-np.clip(z, -30, 30)))


def loss_grad(out, y):
    """Squared error on the move and turn, cross-entropy on the three buttons."""
    g = np.zeros_like(out)
    g[:, :3] = 2 * (out[:, :3] - y[:, :3])
    g[:, 3:] = sigmoid(out[:, 3:]) - y[:, 3:]
    return g / len(out)


def train(model, x, y, epochs, lr, rng, batch=256):
    m = [np.zeros_like(p) for p in model.w + model.b]
    v = [np.zeros_like(p) for p in model.w + model.b]
    step = 0
    for _ in range(epochs):
        order = rng.permutation(len(x))
        for s in range(0, len(x), batch):
            idx = order[s:s + batch]
            acts = model.forward(x[idx])
            delta = loss_grad(acts[-1], y[idx])
            grads_w, grads_b = [], []
            with np.errstate(all="ignore"):
                for k in reversed(range(len(model.w))):
                    grads_w.insert(0, delta.T @ acts[k])
                    grads_b.insert(0, delta.sum(0))
                    if k > 0:
                        delta = (delta @ model.w[k]) * (acts[k] > 0)
            step += 1
            params = model.w + model.b
            for p, gr, mm, vv in zip(params, grads_w + grads_b, m, v):
                mm *= 0.9
                mm += 0.1 * gr
                vv *= 0.999
                vv += 0.001 * gr * gr
                p -= lr * (mm / (1 - 0.9 ** step)) / (np.sqrt(vv / (1 - 0.999 ** step)) + 1e-8)


def report(name, out, y):
    move_err = np.hypot(*(out[:, :2] - y[:, :2]).T) * MOVE_SCALE_IN
    still_err = np.hypot(*y[:, :2].T) * MOVE_SCALE_IN
    turn_err = np.abs(out[:, 2] - y[:, 2]) * 180
    intake_acc = np.mean((out[:, 3] > 0) == (y[:, 3] > 0.5))
    shoot_acc = np.mean((out[:, 4] > 0) == (y[:, 4] > 0.5))
    ramp_acc = np.mean((out[:, 5] > 0) == (y[:, 5] > 0.5))
    print(f"{name}: {len(y)} rows")
    print(f"  where it would be in 1 s: off by {np.median(move_err):.1f} in (median)"
          f"; standing still would be off by {np.median(still_err):.1f} in")
    print(f"  turn: off by {np.median(turn_err):.0f} deg (median)")
    print(f"  intake on/off matches the driver {intake_acc:.0%} (driver had it on {np.mean(y[:, 3]):.0%})")
    print(f"  shoot matches the driver {shoot_acc:.0%} (driver shot {np.mean(y[:, 4]):.0%})")
    print(f"  flower ramp matches the driver {ramp_acc:.0%} (driver had it down {np.mean(y[:, 5]):.0%})")
    return float(np.median(move_err))


def cmd_train(args):
    x, y, groups = dataset(args.logs)
    rng = np.random.default_rng(args.seed)
    files = np.unique(groups)
    if len(files) >= 2:
        val_files = files[-max(1, len(files) // 5):]
        val = np.isin(groups, val_files)
    else:
        val = np.arange(len(x)) >= int(len(x) * 0.8)  # one log: hold out its last fifth
    model = Mlp((SIZE,) + HIDDEN + (6,), rng)
    train(model, x[~val], y[~val], args.epochs, args.lr, rng)
    report("training logs", model.run(x[~val]), y[~val])
    report("held-out logs (never trained on)", model.run(x[val]), y[val])
    model.save(args.out)
    print(f"saved {args.out}: adb push {args.out} /sdcard/FIRST/fsd/model.txt")


def cmd_eval(args):
    model = Mlp.read(args.model)
    x, y, _ = dataset(args.logs)
    report("logs", model.run(x), y)
    for p in args.logs:
        t, mode, _, _ = load(p)
        dt = np.diff(t, append=t[-1])
        spent = {m: dt[mode == m].sum() for m in np.unique(mode)}
        print(f"  {p}: " + ", ".join(f"{m} {s:.0f}s" for m, s in sorted(spent.items())))


def synth_match(rng, seconds=120.0, rate=20):
    """A made-up driver: drives to the nearest ball with the intake on, then to a spot and shoots."""
    rows = []
    x, y, h = rng.uniform(20, 120, 2).tolist() + [rng.uniform(-math.pi, math.pi)]
    balls = rng.uniform(15, 125, (12, 2))
    held, shooting, spot = 0, 0.0, np.array([57.6, 30.1])
    for k in range(int(seconds * rate)):
        t = k / rate
        here = np.array([x, y])
        if shooting > 0:
            goal, intake, shoot = here, 1, 1
            shooting -= 1 / rate
            if shooting <= 0:
                held = 0
        elif held >= 4:
            goal, intake, shoot = spot, 0, 0
            if np.hypot(*(spot - here)) < 3:
                shooting = 1.5
        else:
            near = balls[np.argmin(np.hypot(*(balls - here).T))]
            goal, intake, shoot = near, 1, 0
            if np.hypot(*(near - here)) < 4:
                held += 1
                balls[np.argmin(np.hypot(*(balls - here).T))] = rng.uniform(15, 125, 2)
        step = goal - here
        dist = np.hypot(*step)
        v = step / dist * min(40.0, dist * rate) if dist > 1e-6 else np.zeros(2)
        x, y = x + v[0] / rate, y + v[1] / rate
        want = math.atan2(step[1], step[0]) if dist > 2 else h
        h += float(np.angle(np.exp(1j * (want - h)))) * 0.15
        seen = []
        for b in sorted(balls, key=lambda b: np.hypot(b[0] - x, b[1] - y))[:4]:
            dx, dy = b[0] - x, b[1] - y
            seen += [(dx * math.cos(h) + dy * math.sin(h)) / 72, (-dx * math.sin(h) + dy * math.cos(h)) / 72, 0, 1]
        f = [x / FIELD_IN, y / FIELD_IN, math.sin(h), math.cos(h), v[0] / 60, v[1] / 60, 0,
             min(held, 4) / 4, 1, (seconds - t) / 120] + seen + [0] * 10 + [0]
        rows.append([t, "DRIVER", VERSION] + f + [0, 0, 0, intake, shoot, 0] + [""] * 6)
    return rows


def cmd_synth(args):
    import os
    os.makedirs(args.dir, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    header = ["t", "mode", "version"] + [f"f{i}" for i in range(SIZE)] + \
        "axial lateral yaw intake shoot ramp net_dx net_dy net_dh net_intake net_shoot net_ramp".split()
    for m in range(args.matches):
        with open(os.path.join(args.dir, f"synth_{m:03d}.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(synth_match(rng))
    print(f"wrote {args.matches} made-up logs to {args.dir}")


def main(argv):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("train")
    t.add_argument("logs", nargs="+")
    t.add_argument("--out", default="model.txt")
    t.add_argument("--epochs", type=int, default=40)
    t.add_argument("--lr", type=float, default=1e-3)
    t.add_argument("--seed", type=int, default=0)
    e = sub.add_parser("eval")
    e.add_argument("model")
    e.add_argument("logs", nargs="+")
    s = sub.add_parser("synth")
    s.add_argument("dir")
    s.add_argument("--matches", type=int, default=20)
    s.add_argument("--seed", type=int, default=0)
    args = p.parse_args(argv)
    {"train": cmd_train, "eval": cmd_eval, "synth": cmd_synth}[args.cmd](args)


if __name__ == "__main__":
    main(sys.argv[1:])
