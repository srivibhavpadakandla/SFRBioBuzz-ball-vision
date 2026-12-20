#!/usr/bin/env python3
"""Teach the self-driving network by practice in the simulator (PPO reinforcement learning).

    python3 rl.py train --out model.txt                 # practice from scratch
    python3 rl.py train --init bc.txt --out model.txt   # start from a model train.py made from logs
    python3 rl.py eval model.txt                        # network vs the scripted cycle, in the sim

The result is the same fsd-mlp file MlpPolicy.java loads: adb push it to
/sdcard/FIRST/fsd/model.txt. Uses the GPU when there is one (the DGX Spark), else the CPU.
Needs numpy and torch.
"""
import argparse
import time

import numpy as np
import torch
from torch import nn

import sim

VERSION = 2
HIDDEN = 128


def mlp(out):
    return nn.Sequential(nn.Linear(sim.SIZE, HIDDEN), nn.ReLU(), nn.Linear(HIDDEN, HIDDEN), nn.ReLU(),
                         nn.Linear(HIDDEN, out))


class Agent(nn.Module):
    """Actor: the network that goes on the robot. Its 6 outputs are the move/turn means and the
    intake/shoot/ramp logits, exactly MlpPolicy's outputs. Critic: guesses how good a moment is."""

    def __init__(self):
        super().__init__()
        self.actor = mlp(sim.OUTPUTS)
        self.log_std = nn.Parameter(torch.full((3,), -1.0))
        self.critic = mlp(1)

    def dist(self, obs):
        out = self.actor(obs)
        move = torch.distributions.Normal(out[:, :3], self.log_std.exp())
        buttons = torch.distributions.Bernoulli(logits=out[:, 3:])
        return move, buttons, out

    def act(self, obs):
        move, buttons, _ = self.dist(obs)
        a_move, a_btn = move.sample(), buttons.sample()
        logp = move.log_prob(a_move).sum(1) + buttons.log_prob(a_btn).sum(1)
        return a_move, a_btn, logp

    def evaluate(self, obs, a_move, a_btn):
        move, buttons, _ = self.dist(obs)
        logp = move.log_prob(a_move).sum(1) + buttons.log_prob(a_btn).sum(1)
        ent = move.entropy().sum(1) + buttons.entropy().sum(1)
        return logp, ent, self.critic(obs).squeeze(1)


def to_env_action(a_move, a_btn):
    """Sampled actions in the form the sim (and MlpPolicy) reads: buttons as +/- logits."""
    a = torch.cat([a_move, a_btn * 10 - 5], 1)
    return a.cpu().numpy()


def save(actor, path):
    layers = [m for m in actor if isinstance(m, nn.Linear)]
    with open(path, "w") as f:
        f.write(f"fsd-mlp 1 {VERSION} {sim.SIZE} {len(layers)}\n")
        for layer in layers:
            w = layer.weight.detach().cpu().numpy()
            b = layer.bias.detach().cpu().numpy()
            f.write(f"{w.shape[0]} {w.shape[1]}\n")
            f.write(" ".join(f"{v:.7g}" for v in w.ravel()) + "\n")
            f.write(" ".join(f"{v:.7g}" for v in b) + "\n")


def load(path):
    """An actor from an fsd-mlp file (any hidden sizes)."""
    nums = open(path).read().split()
    if nums[0] != "fsd-mlp" or int(nums[2]) != VERSION or int(nums[3]) != sim.SIZE:
        raise SystemExit(f"{path} is not an fsd-mlp v{VERSION} model with {sim.SIZE} inputs")
    k, layers, mods = 5, int(nums[4]), []
    for i in range(layers):
        r, c = int(nums[k]), int(nums[k + 1])
        k += 2
        lin = nn.Linear(c, r)
        lin.weight.data = torch.tensor(np.array(nums[k:k + r * c], float).reshape(r, c), dtype=torch.float32)
        k += r * c
        lin.bias.data = torch.tensor(np.array(nums[k:k + r], float), dtype=torch.float32)
        k += r
        mods.append(lin)
        if i < layers - 1:
            mods.append(nn.ReLU())
    return nn.Sequential(*mods)


def run_matches(policy, n, matches_each, seed, opponent_skill=1.0):
    """Plays whole matches; policy(field, obs) gives actions. Returns per-match averages."""
    field = sim.Field(n, seed=seed, opponent_skill=opponent_skill)
    obs = field.observe()
    steps = int(round(sim.MATCH_S / sim.DT))
    totals = {"tips": 0.0, "scored": 0.0, "contacts": 0.0, "opp_tips": 0.0, "flower": 0.0,
              "parked": 0.0, "points": 0.0, "opp_points": 0.0, "fouls": 0.0, "win": 0.0}
    for _ in range(matches_each * steps):
        obs, _, _, info = field.step(policy(field, obs))
        for key in totals:
            totals[key] += info[key].sum()
    return {k: v / (n * matches_each) for k, v in totals.items()}


def imitate(actor, device, envs=1024, iters=6, epochs=3, seed=0, every=4, log=print):
    """Teaches the actor to copy sim.teacher_action (DAgger): the teacher drives at first, then
    more and more the student drives while the teacher says what it should have done."""
    rng = np.random.default_rng(seed)
    opt = torch.optim.Adam(actor.parameters(), lr=1e-3)
    xs, ys = [], []
    steps = int(round(sim.MATCH_S / sim.DT))
    for it in range(iters):
        beta = 1.0 - it / max(1, iters - 1)
        field = sim.Field(envs, seed=seed + it, defense=float(rng.uniform(0.2, 0.8)))
        obs = field.observe()
        student = network_policy(actor, device)
        for k in range(steps):
            label = sim.teacher_action(field)
            if k % every == 0:
                xs.append(obs.astype(np.float32))
                ys.append(label.astype(np.float32))
            use_teacher = rng.random(envs) < beta
            act = np.where(use_teacher[:, None], label, student(field, obs))
            obs, _, _, _ = field.step(act)
        x = torch.as_tensor(np.concatenate(xs), device=device)
        y = torch.as_tensor(np.concatenate(ys), device=device)
        for _ in range(epochs):
            for idx in torch.randperm(len(x), device=device).split(8192):
                out = actor(x[idx])
                loss = (out[:, :3] - y[idx, :3]).pow(2).mean() + nn.functional.binary_cross_entropy_with_logits(
                    out[:, 3:], (y[idx, 3:] > 0).float())
                opt.zero_grad()
                loss.backward()
                opt.step()
        r = run_matches(network_policy(actor, device), 256, 1, 999)
        log(f"copying the teacher, pass {it + 1}/{iters} (teacher drives {beta:.0%}): loss {loss.item():.3f}, "
            f"{r['points']:.1f} red points, {r['tips']:.2f} tips, {r['flower']:.1f} from flowers")
    return actor


def network_policy(actor, device):
    def act(field, obs):
        with torch.no_grad():
            return actor(torch.as_tensor(obs, dtype=torch.float32, device=device)).cpu().numpy()
    return act


def report(name, r):
    print(f"  {name:16s} red tips/match {r['tips']:.2f} | our balls in {r['scored']:.1f}"
          f" | from flowers {r['flower']:.1f} | parked {r['parked']:.0%} | our bumps {r['contacts']:.1f}"
          f" | blue tips {r['opp_tips']:.2f} | score {r['points']:.1f}-{r['opp_points']:.1f}"
          f" | fouls {r['fouls']:.1f} | wins {r['win']:.0%}")


def evaluate(actor, device, n=512, seed=123):
    out = {}
    for skill in (1.0, 1.3):
        print(f"  opponents x{skill}:")
        out[("script", skill)] = run_matches(lambda f, o: sim.scripted_action(f), n, 1, seed, skill)
        report("scripted cycle", out[("script", skill)])
        out[("net", skill)] = run_matches(network_policy(actor, device), n, 1, seed, skill)
        report("network", out[("net", skill)])
    return out


def train(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    torch.manual_seed(args.seed)
    agent = Agent().to(device)
    if args.init:
        agent.actor.load_state_dict(load(args.init).state_dict())
        print(f"started from {args.init}")
    opt = torch.optim.Adam(agent.parameters(), lr=args.lr)
    field = sim.Field(args.envs, seed=args.seed, opponent_skill=getattr(args, "opponent_skill", 1.0),
                      defense=getattr(args, "defense", 0.3))
    obs = torch.as_tensor(field.observe(), dtype=torch.float32, device=device)
    T, E = args.steps, args.envs
    print(f"training on {device}: {E} matches at once, {args.updates} updates of {T} steps")
    best, t0 = -1e9, time.time()
    for update in range(1, args.updates + 1):
        buf = {k: [] for k in ("obs", "move", "btn", "logp", "rew", "done", "val")}
        ep_tips = []
        for _ in range(T):
            with torch.no_grad():
                a_move, a_btn, logp = agent.act(obs)
                val = agent.critic(obs).squeeze(1)
            nobs, rew, done, info = field.step(to_env_action(a_move, a_btn))
            for k, v in (("obs", obs), ("move", a_move), ("btn", a_btn), ("logp", logp), ("val", val)):
                buf[k].append(v)
            buf["rew"].append(torch.as_tensor(rew / 10, dtype=torch.float32, device=device))
            buf["done"].append(torch.as_tensor(done, dtype=torch.float32, device=device))
            ep_tips.append(info["tips"].mean())
            obs = torch.as_tensor(nobs, dtype=torch.float32, device=device)
        with torch.no_grad():
            next_val = agent.critic(obs).squeeze(1)
        rew, done, val = (torch.stack(buf[k]) for k in ("rew", "done", "val"))
        adv = torch.zeros_like(rew)
        last = torch.zeros(E, device=device)
        for t in reversed(range(T)):
            nv = next_val if t == T - 1 else val[t + 1]
            delta = rew[t] + args.gamma * nv * (1 - done[t]) - val[t]
            last = delta + args.gamma * args.lam * (1 - done[t]) * last
            adv[t] = last
        ret = adv + val
        flat = {k: torch.stack(buf[k]).reshape(T * E, *buf[k][0].shape[1:]) for k in ("obs", "move", "btn", "logp")}
        adv, ret = adv.reshape(-1), ret.reshape(-1)
        adv = (adv - adv.mean()) / (adv.std() + 1e-8)
        for _ in range(args.epochs):
            for idx in torch.randperm(T * E, device=device).split(args.batch):
                logp, ent, v = agent.evaluate(flat["obs"][idx], flat["move"][idx], flat["btn"][idx])
                ratio = (logp - flat["logp"][idx]).exp()
                pg = -torch.min(ratio * adv[idx], ratio.clamp(1 - args.clip, 1 + args.clip) * adv[idx]).mean()
                loss = pg + 0.5 * (v - ret[idx]).pow(2).mean() - args.entropy * ent.mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(agent.parameters(), 0.5)
                opt.step()
        if update % args.report_every == 0 or update == args.updates:
            rate = sum(ep_tips) * sim.MATCH_S / (T * sim.DT)
            print(f"update {update}: red tips per match (while exploring) ~{rate:.2f}, "
                  f"{(time.time() - t0) / 60:.1f} min")
        if update % args.eval_every == 0 or update == args.updates:
            r = run_matches(network_policy(agent.actor, device), 256, 1, 999)
            report("check", r)
            if r["points"] - r["opp_points"] - 0.2 * r["contacts"] + sim.PARK_VALUE * r["parked"] > best:
                best = r["points"] - r["opp_points"] - 0.2 * r["contacts"] + sim.PARK_VALUE * r["parked"]
                save(agent.actor, args.out)
                print(f"  saved {args.out}")
    if getattr(args, "final_eval", True):
        print("final comparison (fixed test matches):")
        evaluate(load(args.out).to(device), device)


def cmd_eval(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    evaluate(load(args.model).to(device), device)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("train")
    t.add_argument("--out", default="model.txt")
    t.add_argument("--init")
    t.add_argument("--envs", type=int, default=1024)
    t.add_argument("--steps", type=int, default=128)
    t.add_argument("--updates", type=int, default=2000)
    t.add_argument("--epochs", type=int, default=4)
    t.add_argument("--batch", type=int, default=8192)
    t.add_argument("--lr", type=float, default=3e-4)
    t.add_argument("--gamma", type=float, default=0.99)
    t.add_argument("--lam", type=float, default=0.95)
    t.add_argument("--clip", type=float, default=0.2)
    t.add_argument("--entropy", type=float, default=0.003)
    t.add_argument("--seed", type=int, default=0)
    t.add_argument("--report-every", type=int, default=10)
    t.add_argument("--eval-every", type=int, default=50)
    e = sub.add_parser("eval")
    e.add_argument("model")
    args = p.parse_args()
    {"train": train, "eval": cmd_eval}[args.cmd](args)


if __name__ == "__main__":
    main()
