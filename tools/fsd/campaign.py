#!/usr/bin/env python3
"""Keeps improving the self-driving network for as long as it runs (made for the DGX Spark).

Each round trains a challenger from the current champion in the simulator, with a fresh random
seed and gradually tougher opponents, then plays both on the same fixed set of test matches.
The challenger replaces the champion only if it scores more. Everything is kept in --dir:
    champion.txt     the best network so far: this is the file for the robot
    progress.csv     every round's scores
    rounds/          every challenger, kept or not
Stop it any time; start it again and it carries on from the champion.

    nohup python3 campaign.py --dir runs/main > runs/main.log 2>&1 &
"""
import argparse
import csv
import os
import shutil
import time
from types import SimpleNamespace

import numpy as np
import torch

import rl
import sim

TEST_MATCHES = 1024
TEST_SEED = 4242
SETTINGS = ((1.0, 0.3), (1.3, 0.3), (1.0, 0.8))  # (opponent skill, chance of a defender)


def score(actor, device):
    """Mean red points per match over fixed test matches, minus a cost for bumping."""
    totals = []
    for skill, defense in SETTINGS:
        field = sim.Field(TEST_MATCHES, seed=TEST_SEED, opponent_skill=skill, defense=defense)
        obs = field.observe()
        policy = rl.network_policy(actor, device)
        points = bumps = tips = flower = 0.0
        for _ in range(int(round(sim.MATCH_S / sim.DT))):
            obs, _, _, info = field.step(policy(field, obs))
            points += info["points"].sum()
            bumps += info["contacts"].sum()
            tips += info["tips"].sum()
            flower += info["flower"].sum()
        totals.append((points / TEST_MATCHES, bumps / TEST_MATCHES, tips / TEST_MATCHES, flower / TEST_MATCHES))
    t = np.array(totals).mean(0)
    return {"value": t[0] - 0.5 * t[1], "points": t[0], "bumps": t[1], "tips": t[2], "flower": t[3]}


def scripted_score():
    totals = []
    for skill, defense in SETTINGS:
        field = sim.Field(TEST_MATCHES, seed=TEST_SEED, opponent_skill=skill, defense=defense)
        points = bumps = 0.0
        for _ in range(int(round(sim.MATCH_S / sim.DT))):
            _, _, _, info = field.step(sim.scripted_action(field))
            points += info["points"].sum()
            bumps += info["contacts"].sum()
        totals.append((points / TEST_MATCHES, bumps / TEST_MATCHES))
    p, b = np.array(totals).mean(0)
    return {"value": p - 0.5 * b, "points": p, "bumps": b}


def train_round(args, init, out, seed, skill, defense):
    a = SimpleNamespace(out=out, init=init, envs=args.envs, steps=128, updates=args.updates, epochs=4,
                        batch=args.batch, lr=args.lr, gamma=0.995, lam=0.95, clip=0.2, entropy=args.entropy,
                        seed=seed, report_every=50, eval_every=args.updates, opponent_skill=skill,
                        defense=defense, final_eval=False)
    rl.train(a)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dir", default="runs/main")
    p.add_argument("--envs", type=int, default=2048)
    p.add_argument("--batch", type=int, default=16384)
    p.add_argument("--updates", type=int, default=300)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--entropy", type=float, default=0.003)
    p.add_argument("--init", help="a model to start from when there is no champion yet")
    p.add_argument("--rounds", type=int, default=0, help="stop after this many (0: never)")
    p.add_argument("--imitate-iters", type=int, default=8)
    args = p.parse_args()
    os.makedirs(os.path.join(args.dir, "rounds"), exist_ok=True)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    champion = os.path.join(args.dir, "champion.txt")
    log = os.path.join(args.dir, "progress.csv")
    if not os.path.exists(log):
        with open(log, "w", newline="") as f:
            csv.writer(f).writerow(["round", "time", "skill", "defense", "challenger_value", "champion_value",
                                    "kept", "points", "tips", "bumps", "flower"])
    base = scripted_score()
    print(f"scripted cycle on the test matches: {base['points']:.1f} red points, {base['bumps']:.1f} bumps",
          flush=True)
    if not os.path.exists(champion) and not args.init:
        print("no champion yet: first copying the teacher driver", flush=True)
        agent = rl.Agent().to(device)
        rl.imitate(agent.actor, device, envs=args.envs, iters=args.imitate_iters,
                   log=lambda m: print(m, flush=True))
        args.init = os.path.join(args.dir, "rounds", "r0000_copied_teacher.txt")
        rl.save(agent.actor, args.init)
        res = score(agent.actor, device)
        shutil.copy(args.init, champion)
        print(f"copied teacher: {res['points']:.1f} points (teacher-free scripted cycle {base['points']:.1f})",
              flush=True)
    best = score(rl.load(champion).to(device), device) if os.path.exists(champion) else None
    if best:
        print(f"carrying on from {champion}: {best['points']:.1f} points", flush=True)
    rnd = sum(1 for _ in open(log)) - 1
    rng = np.random.default_rng(int(time.time()))
    while args.rounds == 0 or rnd < args.rounds:
        rnd += 1
        skill = float(np.clip(1.0 + 0.02 * rnd + rng.normal(0, 0.1), 0.9, 1.6))  # tougher over time
        defense = float(rng.uniform(0.2, 0.8))
        out = os.path.join(args.dir, "rounds", f"r{rnd:04d}.txt")
        init = champion if os.path.exists(champion) else args.init
        t0 = time.time()
        train_round(args, init, out, int(rng.integers(1 << 30)), skill, defense)
        res = score(rl.load(out).to(device), device)
        kept = best is None or res["value"] > best["value"]
        if kept:
            shutil.copy(out, champion)
            best = res
        with open(log, "a", newline="") as f:
            csv.writer(f).writerow([rnd, time.strftime("%Y-%m-%d %H:%M"), f"{skill:.2f}", f"{defense:.2f}",
                                    f"{res['value']:.2f}", f"{best['value']:.2f}", int(kept),
                                    f"{best['points']:.2f}", f"{best['tips']:.2f}", f"{best['bumps']:.2f}",
                                    f"{best['flower']:.2f}"])
        print(f"round {rnd} ({(time.time() - t0) / 60:.0f} min, opponents x{skill:.2f}): challenger "
              f"{res['points']:.1f} pts {res['bumps']:.1f} bumps -> {'NEW CHAMPION' if kept else 'kept old'};"
              f" champion {best['points']:.1f} pts, {best['tips']:.2f} tips, {best['flower']:.1f} from flowers"
              f" (scripted {base['points']:.1f})", flush=True)


if __name__ == "__main__":
    main()
