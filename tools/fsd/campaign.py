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


def play(make_policy):
    """Means per match over the fixed test matches. value = winning margin (our alliance's points
    minus theirs, fouls included), with a small cost for bumping and extra credit for parking."""
    totals = []
    for skill, defense in SETTINGS:
        field = sim.Field(TEST_MATCHES, seed=TEST_SEED, opponent_skill=skill, defense=defense)
        obs = field.observe()
        policy = make_policy()
        sums = {}
        for _ in range(int(round(sim.MATCH_S / sim.DT))):
            obs, _, _, info = field.step(policy(field, obs))
            for k, v in info.items():
                sums[k] = sums.get(k, 0.0) + float(v.sum())
        totals.append({k: v / TEST_MATCHES for k, v in sums.items()})
    r = {k: float(np.mean([t[k] for t in totals])) for k in totals[0]}
    r["bumps"] = r["contacts"]
    r["margin"] = r["points"] - r["opp_points"]
    r["value"] = r["margin"] - 0.2 * r["bumps"] + sim.PARK_VALUE * r["parked"]
    return r


def score(actor, device):
    return play(lambda: rl.network_policy(actor, device))


def scripted_score():
    return play(lambda: (lambda field, obs: sim.scripted_action(field)))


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
                                    "kept", "points", "opp_points", "win", "tips", "bumps", "fouls", "flower", "parked"])
    base = scripted_score()
    print(f"scripted cycle on the test matches: {base['points']:.1f} to {base['opp_points']:.1f}, "
          f"wins {base['win']:.0%}, {base['bumps']:.1f} bumps",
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
                                    f"{best['points']:.2f}", f"{best['opp_points']:.2f}", f"{best['win']:.3f}",
                                    f"{best['tips']:.2f}", f"{best['bumps']:.2f}", f"{best['fouls']:.2f}",
                                    f"{best['flower']:.2f}", f"{best['parked']:.2f}"])
        print(f"round {rnd} ({(time.time() - t0) / 60:.0f} min, opponents x{skill:.2f}): challenger "
              f"{res['points']:.1f}-{res['opp_points']:.1f} -> {'NEW CHAMPION' if kept else 'kept old'}; champion"
              f" {best['points']:.1f}-{best['opp_points']:.1f}, wins {best['win']:.0%}, {best['tips']:.2f} tips,"
              f" {best['fouls']:.1f} foul pts, {best['flower']:.1f} from flowers, parks {best['parked']:.0%}"
              f" (scripted {base['points']:.1f}-{base['opp_points']:.1f}, wins {base['win']:.0%})", flush=True)


if __name__ == "__main__":
    main()
