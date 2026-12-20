"""A fast simulator of the BioBuzz field, for training the self-driving network.

Many matches run at once as numpy arrays (one row per match). Robot 0 is ours (red) and is
driven by the network; robot 1 is our partner and robots 2-3 are blue, driven by scripted
cycles (sometimes a blue robot plays defense on us). The network sees exactly the numbers
Features.java makes on the robot, with sensor noise, and acts exactly as on the robot: a target
1 s ahead, a heading, intake, shoot and flower ramp, through the same checks as SafetyFilter.java.

The 40 POLLEN are tracked (game manual 10.3): 4 in each FLOWER, 4 in each GARDEN, the rest in
robots or on the floor. A FLOWER only gives up balls to a robot with its ramp down, facing it,
creeping in. Missed shots and the balls spilled by a HIVE TIP land around the hive. Things we
do not know for sure (balls per tip, shot accuracy, motor speed) are drawn at random per match.
"""
import math

import numpy as np

FIELD = 141.5
SIZE = 37
MOVE_SCALE = 36.0
OUTPUTS = 6
MATCH_S = 120.0
DT = 0.1             # the network decides 10 times a second
SUBSTEPS = 2
ROBOTS = 4           # 0 us, 1 partner (red), 2-3 blue
BALLS = 40
FULL = 4
R_COLLIDE = 11.5     # our 16.7 x 18.4 in frame (CAD), as a circle for bumping
FRONT_IN = 9.2       # centre to front bumper
HOLD_S = 0.6         # like Pedro's hold: speed = distance / this
ACCEL = 150.0
TURN_GAIN, MAX_TURN = 3.0, 4.0
INTAKE_REACH, INTAKE_HALF_ANGLE = 15.0, math.radians(40)
RAMP_LOWER_S = 0.7   # RobotConfig.FLOWER_LOWER_TIME
RAMP_MAX_SPEED = 25.0
FLOWER_REACH, FLOWER_FACE, FLOWER_SPEED, FLOWER_EVERY_S = 5.0, math.radians(25), 15.0, 0.5
SHOT_MIN, SHOT_MAX = 24.0, 54.0  # inside 16 in the turret stops; ShooterConfig covers 27-54 in
SHOT_COOLDOWN = 0.3
CAMERA_HALF_FOV, CAMERA_RANGE = math.radians(27.5), 72.0
ROBOT_SEE_RANGE, ROBOT_SEE_HALF_FOV = 96.0, math.radians(60)
WALL_MARGIN, ROBOT_CLEARANCE = 10.0, 26.0  # SafetyFilter.java

# Hive cells (Drivetrain.getPedroDistanceToHive): [team][garden cell, park cell].
CELLS = np.array([[[59.556, 53.84], [59.556, 80.759]], [[85.2165, 53.84], [85.2165, 80.759]]])
SPOTS = np.array([[[57.56, 30.09], [57.56, 111.41]], [[83.94, 30.09], [83.94, 111.41]]])
HIVE_CENTRE = np.array([[59.556, 67.3], [85.2165, 67.3]])
# Hive frame legs and flowers (AutoBase.initBass), as {x0, y0, x1, y1}.
STRUCTURES = np.array([[46, 50, 48.6, 91.4], [93.9, 50, 96.5, 91.4], [43.4, 137.7, 50.1, 141.5],
                       [137.7, 91.4, 141.5, 98.1], [91.15, 0, 97.8, 3.8], [0, 43.65, 3.8, 50.35]])
# Where a robot's front must be to take from each flower, and which way it faces (AutoBase).
FLOWER_SPOT = np.array([[46.75, 134.5], [134.5, 94.75], [94.5, 7.0], [7.0, 47.0]])
FLOWER_FACING = np.array([np.pi / 2, 0.0, -np.pi / 2, np.pi])
GARDEN = np.array([[[6.0, 6.0], [6.0, 24.0]], [[135.5, 6.0], [135.5, 24.0]]])   # a line of balls
LOADING = np.array([[0, 86, 11, 109], [130.5, 37, 141.5, 60]])                   # park zones
PARK_OVERLAP = 8.0   # parked when our body (not just our centre) is over the zone
TEAM = np.array([0, 0, 1, 1])
FLOOR, FLIGHT, AWAY = 0, 1, 2


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Field:
    def __init__(self, n, seed=0, opponent_skill=1.0, noise=True, defense=0.3):
        self.n = n
        self.rng = np.random.default_rng(seed)
        self.opponent_skill = opponent_skill
        self.noise = noise          # False: perfect sensors, for checking against Features.java
        self.defense = defense      # chance a blue robot spends the match blocking us
        z = lambda *s, t=float: np.zeros((n,) + s, t)
        self.pos, self.vel, self.head = z(ROBOTS, 2), z(ROBOTS, 2), z(ROBOTS)
        self.omega = z()
        self.held, self.cool = z(ROBOTS, t=int), z(ROBOTS)
        self.contact = z(ROBOTS, t=bool)
        self.ramp, self.ramp_t, self.flower_cool = z(ROBOTS, t=bool), z(ROBOTS), z(ROBOTS)
        self.ball, self.bstate, self.btime = z(BALLS, 2), z(BALLS, t=int), z(BALLS)
        self.flower = z(4, t=int)
        self.hive_up, self.hive_in, self.tips = z(2, t=int), z(2, t=int), z(2, t=int)
        self.t, self.vmax = z(), z(ROBOTS)
        self.tip_balls, self.hit_rate = z(t=int), z()
        self.shooting = z(ROBOTS, t=bool)
        self.defender = z(t=bool)
        self.reset(np.ones(n, bool))

    # ---------- setup: a random moment at the start of TELEOP ----------
    def reset(self, which):
        rng, k = self.rng, int(which.sum())
        if k == 0:
            return
        x0 = np.concatenate([rng.uniform(15, 55, (k, 2)), rng.uniform(86, 126, (k, 2))], axis=1)
        self.pos[which] = np.stack([x0, rng.uniform(15, 126, (k, ROBOTS))], axis=-1)
        self.vel[which] = 0
        self.head[which] = rng.uniform(-np.pi, np.pi, (k, ROBOTS))
        self.omega[which] = 0
        self.held[which] = rng.integers(0, FULL + 1, (k, ROBOTS))
        self.cool[which] = 0
        self.contact[which] = False
        self.ramp[which] = False
        self.ramp_t[which] = 0
        self.flower_cool[which] = 0
        self.flower[which] = rng.integers(0, 5, (k, 4))
        self.hive_up[which] = rng.choice([-1, 1], (k, 2))
        self.hive_in[which] = 0
        self.tips[which] = 0
        self.t[which] = 0
        self.vmax[which] = rng.uniform(40, 65, (k, ROBOTS))
        self.vmax[which, 2:] *= self.opponent_skill
        self.tip_balls[which] = rng.integers(4, 9, k)
        self.hit_rate[which] = rng.uniform(0.5, 0.85, k)
        self.shooting[which] = False
        self.defender[which] = rng.random(k) < self.defense
        # The rest of the 40 balls: some in the gardens, the others on the floor.
        idx = np.nonzero(which)[0]
        for e in idx:
            away = int(self.held[e].sum() + self.flower[e].sum())
            balls = np.zeros((BALLS, 2))
            state = np.full(BALLS, AWAY)
            free = BALLS - away
            garden = min(free, int(rng.integers(0, 9)))
            for g in range(garden):
                team, j = g % 2, g // 2
                a, b = GARDEN[team]
                balls[g] = a + (b - a) * (j / 3.0)
            balls[garden:free] = rng.uniform(12, FIELD - 12, (free - garden, 2))
            state[:free] = FLOOR
            self.ball[e], self.bstate[e], self.btime[e] = balls, state, 0

    def up_cell(self, team):
        return CELLS[team][(self.hive_up[:, team] > 0).astype(int)]

    def shoot_spot(self, team):
        return SPOTS[team][(self.hive_up[:, team] > 0).astype(int)]

    # ---------- scripted robots ----------
    def scripted(self, r):
        """CycleBrain.java for robot r (ground balls only): target, heading, intake, shoot, ramp."""
        team = TEAM[r]
        p = self.pos[:, r]
        d = np.linalg.norm(self.ball - p[:, None], axis=-1)
        d[self.bstate != FLOOR] = np.inf
        nearest = self.ball[np.arange(self.n), d.argmin(1)]
        has_ball = np.isfinite(d.min(1))
        spot = self.shoot_spot(team)
        at_spot = np.linalg.norm(spot - p, axis=1) < 6
        self.shooting[:, r] |= (self.held[:, r] >= FULL) & at_spot
        self.shooting[:, r] &= self.held[:, r] > 0
        going = (self.held[:, r] >= FULL) & ~self.shooting[:, r]
        target = np.where(going[:, None], spot, np.where(has_ball[:, None], nearest, p))
        target = np.where(self.shooting[:, r][:, None], p, target)
        if r >= 2:  # a defender sits between us and our shooting spot
            block = 0.5 * (self.pos[:, 0] + self.shoot_spot(0))
            target = np.where(self.defender[:, None], block, target)
        to = target - p
        face = np.where(np.linalg.norm(to, axis=1) > 2, np.arctan2(to[:, 1], to[:, 0]), self.head[:, r])
        intake = ~going & ~self.shooting[:, r]
        return target, face, intake, self.shooting[:, r].copy(), np.zeros(self.n, bool)

    # ---------- what our robot sees ----------
    def observe(self):
        n, rng = self.n, self.rng
        noise = 1.0 if self.noise else 0.0
        p, h = self.pos[:, 0], self.head[:, 0]
        f = np.zeros((n, SIZE))
        f[:, 0] = p[:, 0] / FIELD
        f[:, 1] = p[:, 1] / FIELD
        f[:, 2] = np.sin(h)
        f[:, 3] = np.cos(h)
        f[:, 4:6] = self.vel[:, 0] / 60
        f[:, 6] = self.omega / 6
        miscount = (rng.random(n) < 0.1) & self.noise  # the beam-break counter misses a ball
        f[:, 7] = np.clip(self.held[:, 0] - miscount, 0, FULL) / FULL
        known = (rng.random(n) < 0.85) | (not self.noise)  # the Limelight does not always see tags
        f[:, 8] = np.where(known, self.hive_up[:, 0], 0)
        f[:, 9] = np.maximum(0, MATCH_S - self.t) / MATCH_S

        rel = self.ball - p[:, None]
        c, s = np.cos(h)[:, None], np.sin(h)[:, None]
        fwd = rel[..., 0] * c + rel[..., 1] * s + noise * rng.normal(0, 1.5, (n, BALLS))
        left = -rel[..., 0] * s + rel[..., 1] * c + noise * rng.normal(0, 1.5, (n, BALLS))
        dist = np.hypot(fwd, left)
        seen = (self.bstate == FLOOR) & (fwd > 0) & (np.abs(np.arctan2(left, fwd)) < CAMERA_HALF_FOV) \
            & (dist < CAMERA_RANGE) & ((rng.random((n, BALLS)) > 0.1) | (not self.noise))
        order = np.argsort(np.where(seen, dist, np.inf), axis=1)[:, :4]
        rows = np.arange(n)[:, None]
        ok = seen[rows, order]
        f[:, 10:26] = np.stack([fwd[rows, order] / 72, left[rows, order] / 72,
                                np.zeros((n, 4)), np.ones((n, 4))], axis=-1).reshape(n, 16) \
            * np.repeat(ok, 4, axis=1)

        others = self.pos[:, 1:] - p[:, None]
        odist = np.linalg.norm(others, axis=-1)
        bearing = wrap(np.arctan2(others[..., 1], others[..., 0]) - h[:, None])
        oseen = (odist < ROBOT_SEE_RANGE) & (np.abs(bearing) < ROBOT_SEE_HALF_FOV)
        oorder = np.argsort(np.where(oseen, odist, np.inf), axis=1)[:, :2]
        ook = oseen[rows, oorder]
        noisy = others + noise * rng.normal(0, 2.0, others.shape)
        block = np.concatenate([noisy[rows, oorder] / 72, self.vel[:, 1:][rows, oorder] / 60,
                                np.ones((n, 2, 1))], axis=-1)
        f[:, 26:36] = (block * ook[..., None]).reshape(n, 10)
        f[:, 36] = self.ramp[:, 0]
        return f

    # ---------- one decision step ----------
    def step(self, action):
        """action: (n, 6) = dx, dy, dh (scaled), intake, shoot, ramp logits, like MlpPolicy."""
        n = self.n
        targets, faces = np.zeros((n, ROBOTS, 2)), np.zeros((n, ROBOTS))
        intake, shoot, ramp = (np.zeros((n, ROBOTS), bool) for _ in range(3))
        targets[:, 0] = self.safe_target(self.pos[:, 0] + action[:, :2] * MOVE_SCALE)
        faces[:, 0] = self.head[:, 0] + action[:, 2] * np.pi
        intake[:, 0], shoot[:, 0], ramp[:, 0] = action[:, 3] > 0, action[:, 4] > 0, action[:, 5] > 0
        for r in range(1, ROBOTS):
            targets[:, r], faces[:, r], intake[:, r], shoot[:, r], ramp[:, r] = self.scripted(r)

        before = self.tips.copy()
        new_contact = np.zeros((n, ROBOTS), bool)
        collected, flowered, scored, wasted = (np.zeros((n, ROBOTS), int) for _ in range(4))
        h0 = self.head[:, 0].copy()
        for _ in range(SUBSTEPS):
            dt = DT / SUBSTEPS
            self.set_ramp(ramp, dt)
            self.move(targets, faces, dt)
            new_contact |= self.collide()
            collected += self.ground_intake(intake)
            flowered += self.flower_intake(intake, dt)
            s, w = self.do_shoot(shoot, dt)
            scored += s
            wasted += w
            self.land(dt)
        self.omega = wrap(self.head[:, 0] - h0) / DT
        self.t += DT

        team_tips = self.tips - before
        done = self.t >= MATCH_S - 1e-9
        x0, y0, x1, y1 = LOADING[0] + np.array([-PARK_OVERLAP, -PARK_OVERLAP, PARK_OVERLAP, PARK_OVERLAP])
        parked = done & (self.pos[:, 0, 0] > x0) & (self.pos[:, 0, 0] < x1) \
            & (self.pos[:, 0, 1] > y0) & (self.pos[:, 0, 1] < y1)
        cell_points = np.where(done, 2 * self.hive_in[:, 0], 0)
        reward = (20 * team_tips[:, 0] + 3 * scored[:, 0] + 0.3 * collected[:, 0] + 0.6 * flowered[:, 0]
                  - 2 * new_contact[:, 0] - 0.5 * wasted[:, 0] + 5 * parked + cell_points)
        info = {"tips": team_tips[:, 0], "scored": scored[:, 0], "contacts": new_contact[:, 0],
                "opp_tips": team_tips[:, 1], "flower": flowered[:, 0], "parked": parked,
                "points": 20 * team_tips[:, 0] + 5 * parked + cell_points}
        self.reset(done)
        return self.observe(), reward, done, info

    def safe_target(self, want):
        """SafetyFilter.clampTarget then filterVelocity, for our robot."""
        t = np.clip(want, WALL_MARGIN, FIELD - WALL_MARGIN)
        for x0, y0, x1, y1 in STRUCTURES:
            inside = (t[:, 0] > x0) & (t[:, 0] < x1) & (t[:, 1] > y0) & (t[:, 1] < y1)
            gaps = np.stack([t[:, 0] - x0, x1 - t[:, 0], t[:, 1] - y0, y1 - t[:, 1]], 1)
            k = gaps.argmin(1)
            t[:, 0] = np.where(inside & (k == 0), x0, np.where(inside & (k == 1), x1, t[:, 0]))
            t[:, 1] = np.where(inside & (k == 2), y0, np.where(inside & (k == 3), y1, t[:, 1]))
        p = self.pos[:, 0]
        step = t - p
        for r in range(1, ROBOTS):
            d = self.pos[:, r] - p
            dist = np.linalg.norm(d, axis=1)
            u = d / np.maximum(dist, 1e-6)[:, None]
            toward = (step * u).sum(1)
            close = (dist < ROBOT_CLEARANCE) & (toward > 0)
            step = step - np.where(close, toward, 0)[:, None] * u
        return p + step

    def set_ramp(self, ramp, dt):
        self.ramp_t = np.where(ramp, np.where(self.ramp, self.ramp_t + dt, dt), 0)
        self.ramp = ramp

    def move(self, targets, faces, dt):
        want = (targets - self.pos) / HOLD_S
        speed = np.linalg.norm(want, axis=-1, keepdims=True)
        cap = np.where(self.ramp, np.minimum(self.vmax, RAMP_MAX_SPEED), self.vmax)
        want *= np.minimum(1, cap[..., None] / np.maximum(speed, 1e-6))
        dv = want - self.vel
        mag = np.linalg.norm(dv, axis=-1, keepdims=True)
        dv *= np.minimum(1, ACCEL * dt / np.maximum(mag, 1e-6))
        self.vel += dv
        self.pos += self.vel * dt
        turn = np.clip(TURN_GAIN * wrap(faces - self.head), -MAX_TURN, MAX_TURN)
        self.turn_rate = turn
        self.head = wrap(self.head + turn * dt)

    def collide(self):
        """Pushes robots out of walls, structures and each other; True where a bump starts."""
        touch = np.zeros(self.pos.shape[:2], bool)
        lo, hi = R_COLLIDE, FIELD - R_COLLIDE
        touch |= ((self.pos < lo) | (self.pos > hi)).any(-1)
        self.pos = np.clip(self.pos, lo, hi)
        for x0, y0, x1, y1 in STRUCTURES:
            near = np.stack([np.clip(self.pos[..., 0], x0, x1), np.clip(self.pos[..., 1], y0, y1)], -1)
            d = self.pos - near
            dist = np.linalg.norm(d, axis=-1)
            hit = dist < R_COLLIDE
            push = (R_COLLIDE - dist) / np.maximum(dist, 1e-6)
            self.pos += np.where(hit[..., None], d * push[..., None], 0)
            touch |= hit
        for a in range(ROBOTS):
            for b in range(a + 1, ROBOTS):
                d = self.pos[:, a] - self.pos[:, b]
                dist = np.linalg.norm(d, axis=1)
                hit = dist < 2 * R_COLLIDE
                push = (2 * R_COLLIDE - dist) / 2 / np.maximum(dist, 1e-6)
                self.pos[:, a] += np.where(hit[:, None], d * push[:, None], 0)
                self.pos[:, b] -= np.where(hit[:, None], d * push[:, None], 0)
                touch[:, a] |= hit
                touch[:, b] |= hit
        # Pressing on a flower to take balls from it is not a bump.
        for r in range(ROBOTS):
            touch[:, r] &= ~self.at_flower(r)
        started = touch & ~self.contact
        self.contact = touch
        self.vel = np.where(touch[..., None], self.vel * 0.3, self.vel)
        return started

    def at_flower(self, r):
        front = self.pos[:, r] + FRONT_IN * np.stack([np.cos(self.head[:, r]), np.sin(self.head[:, r])], 1)
        d = np.linalg.norm(front[:, None] - FLOWER_SPOT[None], axis=-1)
        facing = np.abs(wrap(self.head[:, r][:, None] - FLOWER_FACING[None])) < FLOWER_FACE
        return ((d < FLOWER_REACH) & facing).any(1)

    def ground_intake(self, intake):
        got = np.zeros((self.n, ROBOTS), int)
        rows = np.arange(self.n)
        for r in range(ROBOTS):
            rel = self.ball - self.pos[:, r][:, None]
            dist = np.linalg.norm(rel, axis=-1)
            ang = np.abs(wrap(np.arctan2(rel[..., 1], rel[..., 0]) - self.head[:, r][:, None]))
            can = (self.bstate == FLOOR) & (dist < INTAKE_REACH) & (ang < INTAKE_HALF_ANGLE)
            can &= (intake[:, r] & (self.held[:, r] < FULL))[:, None]
            take = can.any(1)
            idx = np.where(can, dist, np.inf).argmin(1)
            self.bstate[rows[take], idx[take]] = AWAY
            self.held[take, r] += 1
            got[:, r] = take
        return got

    def flower_intake(self, intake, dt):
        """Ramp down for 0.7 s, facing a flower, front at its bottom opening, creeping: a ball
        comes out every 0.5 s while the flower has any."""
        got = np.zeros((self.n, ROBOTS), int)
        self.flower_cool = np.maximum(0, self.flower_cool - dt)
        rows = np.arange(self.n)
        for r in range(ROBOTS):
            front = self.pos[:, r] + FRONT_IN * np.stack([np.cos(self.head[:, r]), np.sin(self.head[:, r])], 1)
            d = np.linalg.norm(front[:, None] - FLOWER_SPOT[None], axis=-1)
            facing = np.abs(wrap(self.head[:, r][:, None] - FLOWER_FACING[None])) < FLOWER_FACE
            which = np.where((d < FLOWER_REACH) & facing, d, np.inf).argmin(1)
            ok = np.isfinite(np.where((d < FLOWER_REACH) & facing, d, np.inf).min(1))
            ok &= intake[:, r] & (self.ramp_t[:, r] >= RAMP_LOWER_S) & (self.held[:, r] < FULL)
            ok &= np.linalg.norm(self.vel[:, r], axis=1) < FLOWER_SPEED
            ok &= self.flower_cool[:, r] <= 0
            ok &= self.flower[rows, which] > 0
            self.flower[rows[ok], which[ok]] -= 1
            self.held[ok, r] += 1
            self.flower_cool[ok, r] = FLOWER_EVERY_S
            got[:, r] = ok
        return got

    def launch(self, e_idx, where, spread, flight_s):
        """Puts one AWAY ball per listed match into the air, landing near where (n, 2)."""
        for e, (x, y) in zip(e_idx, where):
            slots = np.nonzero(self.bstate[e] == AWAY)[0]
            if len(slots) == 0:
                continue  # cannot happen while the count is right; never lose the match over it
            s = slots[0]
            land = np.array([x, y]) + self.rng.normal(0, spread, 2)
            self.ball[e, s] = np.clip(land, 12, FIELD - 12)
            self.bstate[e, s] = FLIGHT
            self.btime[e, s] = flight_s

    def land(self, dt):
        self.btime = np.where(self.bstate == FLIGHT, self.btime - dt, self.btime)
        self.bstate = np.where((self.bstate == FLIGHT) & (self.btime <= 0), FLOOR, self.bstate)

    def do_shoot(self, shoot, dt):
        """Shots go in by range, the robot's speed and turning, and the match's shooter quality.
        A miss lands near the hive. Enough balls in the up cell tip the hive and spill them."""
        scored = np.zeros((self.n, ROBOTS), int)
        wasted = np.zeros((self.n, ROBOTS), int)
        self.cool = np.maximum(0, self.cool - dt)
        turn = getattr(self, "turn_rate", np.zeros((self.n, ROBOTS)))
        for r in range(ROBOTS):
            team = TEAM[r]
            fire = shoot[:, r] & (self.held[:, r] > 0) & (self.cool[:, r] <= 0)
            dist = np.linalg.norm(self.up_cell(team) - self.pos[:, r], axis=1)
            in_range = (dist >= SHOT_MIN) & (dist <= SHOT_MAX)
            speed = np.linalg.norm(self.vel[:, r], axis=1)
            p_hit = self.hit_rate * np.exp(-speed / 45) * np.exp(-np.abs(turn[:, r]) / 3) * in_range
            if r >= 2:
                p_hit = np.minimum(1, p_hit * self.opponent_skill)
            hit = fire & (self.rng.random(self.n) < p_hit)
            miss = fire & ~hit
            self.held[fire, r] -= 1
            self.cool[fire, r] = SHOT_COOLDOWN
            scored[:, r] = hit
            wasted[:, r] = fire & ~in_range
            self.launch(np.nonzero(miss)[0], HIVE_CENTRE[team][None].repeat(miss.sum(), 0), 18, 1.0)
            self.hive_in[:, team] += hit
            tip = self.hive_in[:, team] >= self.tip_balls
            for e in np.nonzero(tip)[0]:
                spill = int(self.hive_in[e, team])
                self.launch([e] * spill, [HIVE_CENTRE[team]] * spill, 20, 1.5)
            self.hive_up[tip, team] *= -1
            self.hive_in[tip, team] = 0
            self.tips[tip, team] += 1
        return scored, wasted

    def ball_count(self):
        """Every one of the 40 balls, wherever it is: should always be 40."""
        return (self.bstate != AWAY).sum(1) + self.held.sum(1) + self.flower.sum(1) + self.hive_in.sum(1)


def scripted_action(field):
    """Our robot driven by the scripted cycle, as network-style outputs (for comparison)."""
    target, face, intake, shoot, ramp = field.scripted(0)
    move = (target - field.pos[:, 0]) / MOVE_SCALE
    turn = wrap(face - field.head[:, 0]) / np.pi
    b = lambda x: np.where(x, 5.0, -5.0)
    return np.column_stack([move, turn, b(intake), b(shoot), b(ramp)])


PARK_SPOT = np.array([10.4, 97.2])   # CompTeleOpBase parkPtRed
OUR_FLOWERS = (3, 0)                 # left-wall (garden side) and top-wall flowers
FLOWER_FAR_IN = 40.0                 # go to a flower when the nearest floor ball is further than this
PARK_AT_S = 8.0                      # start parking with this many seconds left


def teacher_action(field):
    """The best hand-written driver for our robot: the scripted cycle, plus emptying our flowers
    (ramp down, creep in) when no floor ball is close, plus parking at the end. It knows how many
    balls each flower holds, which the robot cannot see; the network learns to guess."""
    n = field.n
    act = scripted_action(field)
    p, h = field.pos[:, 0], field.head[:, 0]
    d = np.linalg.norm(field.ball - p[:, None], axis=-1)
    d[field.bstate != FLOOR] = np.inf
    far = d.min(1) > FLOWER_FAR_IN
    collecting = (field.held[:, 0] < FULL) & ~field.shooting[:, 0]
    best = np.full(n, -1)
    best_d = np.full(n, np.inf)
    for k in OUR_FLOWERS:
        stand = FLOWER_SPOT[k] - (FRONT_IN + 1) * np.array([np.cos(FLOWER_FACING[k]), np.sin(FLOWER_FACING[k])])
        dist = np.linalg.norm(stand - p, axis=1)
        ok = (field.flower[:, k] > 0) & (dist < best_d)
        best = np.where(ok, k, best)
        best_d = np.where(ok, dist, best_d)
    go = far & collecting & (best >= 0)
    k = np.maximum(best, 0)
    face = FLOWER_FACING[k]
    direction = np.stack([np.cos(face), np.sin(face)], 1)
    stand = FLOWER_SPOT[k] - (FRONT_IN + 1) * direction
    close = best_d < 12
    target = np.where(close[:, None], FLOWER_SPOT[k] - (FRONT_IN - 2) * direction, stand)
    move = (target - p) / MOVE_SCALE
    turn = wrap(face - h) / np.pi
    b = lambda x: np.where(x, 5.0, -5.0)
    flower_act = np.column_stack([move, turn, b(np.ones(n, bool)), b(np.zeros(n, bool)), b(close)])
    act = np.where(go[:, None], flower_act, act)
    park = (MATCH_S - field.t) < PARK_AT_S
    park_act = np.column_stack([(PARK_SPOT - p) / MOVE_SCALE, np.zeros(n), b(np.zeros(n, bool)),
                                b(field.held[:, 0] > 0), b(np.zeros(n, bool))])
    act = np.where(park[:, None], park_act, act)
    move = act[:, :2]
    norm = np.linalg.norm(move, axis=1, keepdims=True)
    act[:, :2] = move * np.minimum(1, 1.5 / np.maximum(norm, 1e-6))  # keep labels in a learnable range
    return act
