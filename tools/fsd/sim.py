"""A fast simulator of a BioBuzz TELEOP period, for training the self-driving network.

Many matches run at once as numpy arrays (one row per match). Robot 0 is ours (red) and is
driven by the network; robot 1 is our partner and robots 2-3 are blue, driven by scripted
cycles (sometimes a blue robot plays defense on us). The network sees exactly the numbers
Features.java makes on the robot, with sensor noise, and acts exactly as on the robot: a target
1 s ahead, a heading, intake, shoot and flower ramp, through the same checks as SafetyFilter.java.

The game follows the BioBuzz manual (TU14), section 10 and the G4xx rules:
  - 40 POLLEN and 8 NECTAR per alliance (9.3, 10.3). 3 NECTAR start in each up CELL; 5 wait in
    the ALLIANCE AREA. The human player enters one through the LOADING ZONE per TIP of their hive
    and the rest with 60 s left (G426, G427). Robots never control the other side's NECTAR (G408)
    and hold at most 4 (G407).
  - LAUNCHING into the up CELL tips the HIVE (20) and spills what was in it. At the end each ball in
    an up CELL scores 2, each ball in an alliance's GARDEN 1, PARK in the LOADING ZONE 5.
  - FLOWERS: POLLEN comes out of the bottom only with the ramp (G418). Balls go in the top; the
    alliance with the top-most NECTAR owns it (2 per ball in it), the bottom-most NECTAR earns 5.
    NECTAR into a FLOWER before 60 s left is a MAJOR FOUL (G410).
  - FOULS give the other alliance points: PINNING over 3 s (G421, 20 per 3 s), ramming the HIVE
    frame (G417, 20), early FLOWER NECTAR (20).
The score is the whole alliance's, and the network is rewarded for the winning margin.
Things we do not know for sure (balls per tip, shot accuracy, motor speed, whether a robot can
put balls in a FLOWER top) are drawn at random per match.
"""
import math

import numpy as np

FIELD = 141.5
SIZE = 37
MOVE_SCALE = 36.0
OUTPUTS = 6
MATCH_S = 120.0      # TELEOP (manual 10.4); the network does not run in AUTO
ENDGAME_S = 60.0     # NECTAR may go in FLOWERS, and all of it enters, with this much left
DT = 0.1             # the network decides 10 times a second
SUBSTEPS = 2
ROBOTS = 4           # 0 us, 1 partner (red), 2-3 blue
POLLEN, NECTAR_EACH, STAGED_NECTAR, CELL_NECTAR = 40, 8, 5, 3
BALLS = POLLEN + 2 * NECTAR_EACH
KIND = np.array([0] * POLLEN + [1] * NECTAR_EACH + [2] * NECTAR_EACH)  # 0 pollen, 1 red, 2 blue nectar
FULL = 4             # G407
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
FLOWER_SHOT_MIN, FLOWER_SHOT_MAX, FLOWER_SHOT_FACE = 10.0, 40.0, math.radians(30)
OUR_FLOWER_SHOT = False  # can our robot put balls in the top of a FLOWER? (unknown: set when known)
CAMERA_HALF_FOV, CAMERA_RANGE = math.radians(27.5), 72.0
ROBOT_SEE_RANGE, ROBOT_SEE_HALF_FOV = 96.0, math.radians(60)
WALL_MARGIN, ROBOT_CLEARANCE = 10.0, 26.0  # SafetyFilter.java
PIN_S, FOUL, HIVE_RAM_SPEED = 3.0, 20, 55.0  # ramming: driving straight into the frame this fast
TIP, PARK, CELL_BALL, GARDEN_BALL, FLOWER_BALL, BOTTOM_NECTAR = 20, 5, 2, 1, 2, 5  # Table 10-2
OPP_WEIGHT = 0.5     # how much the opponents' points count against our reward (1 = pure margin)
HUMAN_ENTRY_S = 1.5  # the human player enters one NECTAR this often
# Calibrated on 36,876 real alliance results from FTCScout (realdata/fetch_scores.py):
AUTO_TIP_CHANCE = 0.4    # 39% of alliances tip in AUTO
FLOWER_SHOT_CHANCE = 0.02  # 1% of alliances ever score a FLOWER
PARK_CHANCE = 0.9        # 94% of alliances score TELEOP park points
OUR_NECTAR_INTAKE = False  # our robot cannot pick up NECTAR (other robots can)
# Parking only scores on the very last step, so training adds a pull toward the park zone in
# the last PARK_WINDOW_S and a bonus for ending parked. PARK_VALUE is what one park is worth
# when picking the best network, on top of its 5 real points.
ROBOT_PARK_LEFT_S = 10.0  # MatchClock.PARK_LEFT_S
PARK_WINDOW_S, PARK_PULL, PARK_BONUS, PARK_VALUE = 10.0, 0.3, 15.0, 10.0

# Hive cells (Drivetrain.getPedroDistanceToHive): [team][garden cell, park cell].
CELLS = np.array([[[59.556, 53.84], [59.556, 80.759]], [[85.2165, 53.84], [85.2165, 80.759]]])
SPOTS = np.array([[[57.56, 30.09], [57.56, 111.41]], [[83.94, 30.09], [83.94, 111.41]]])
HIVE_CENTRE = np.array([[59.556, 67.3], [85.2165, 67.3]])
# Hive frame legs and flowers (AutoBase.initBass), as {x0, y0, x1, y1}.
STRUCTURES = np.array([[46, 50, 48.6, 91.4], [93.9, 50, 96.5, 91.4], [43.4, 137.7, 50.1, 141.5],
                       [137.7, 91.4, 141.5, 98.1], [91.15, 0, 97.8, 3.8], [0, 43.65, 3.8, 50.35]])
HIVE_FRAMES = 2      # the first STRUCTURES are the hive frames
FLOWER_TOP = 0.5 * (STRUCTURES[2:, :2] + STRUCTURES[2:, 2:])
# Where a robot's front must be to take from each flower, and which way it faces (AutoBase).
FLOWER_SPOT = np.array([[46.75, 134.5], [134.5, 94.75], [94.5, 7.0], [7.0, 47.0]])
FLOWER_FACING = np.array([np.pi / 2, 0.0, -np.pi / 2, np.pi])
GARDEN = np.array([[[6.0, 6.0], [6.0, 24.0]], [[135.5, 6.0], [135.5, 24.0]]])   # a line of balls
GARDEN_ZONE = np.array([[0, 0, 12, 30], [129.5, 0, 141.5, 30]])
LOADING = np.array([[0, 86, 11, 109], [130.5, 37, 141.5, 60]])                   # park zones
PARK_OVERLAP = 8.0   # parked when our body (not just our centre) is over the zone
PARK_SPOTS = np.array([[10.4, 97.2], [131.1, 48.4]])  # CompTeleOpBase parkPt
PARTNER_PARK = PARK_SPOTS + np.array([[0, 18.0], [0, -18.0]])  # the zone fits both robots
TEAM = np.array([0, 0, 1, 1])
FLOOR, FLIGHT, AWAY = 0, 1, 2


PARK_CLEAR_Y = 106.0                      # above the hive frames (top 91.4) with room for the robot
FRAME_GAPS_X = np.array([28.0, 71.0, 115.0])  # columns clear of both hive frames


def park_route(p):
    """Where to head next on the way to our park spot, the way the Bass planner would go: a straight
    line crossing a hive frame is replaced by stepping into a clear column, up past the frames,
    then across."""
    spot = PARK_SPOTS[0]
    blocked = np.zeros(len(p), bool)
    for k in range(HIVE_FRAMES):
        x0, y0, x1, y1 = STRUCTURES[k]
        for t in np.linspace(0, 1, 25):
            q = p + t * (spot - p)
            blocked |= in_box(q, (x0, y0, x1, y1), 9.0)
    frames = STRUCTURES[:HIVE_FRAMES]
    in_column = np.zeros(len(p), bool)
    for x0, _, x1, _ in frames:
        in_column |= (p[:, 0] > x0 - 9.0) & (p[:, 0] < x1 + 9.0)
    gap = FRAME_GAPS_X[np.abs(p[:, 0:1] - FRAME_GAPS_X[None]).argmin(1)]
    below = p[:, 1] < PARK_CLEAR_Y - 6
    side = np.column_stack([gap, p[:, 1]])
    up = np.column_stack([p[:, 0], np.full(len(p), PARK_CLEAR_Y)])
    route = np.where((blocked & below & in_column)[:, None], side,
                     np.where((blocked & below)[:, None], up, spot))
    return route


def in_box(p, box, grow=0.0):
    x0, y0, x1, y1 = box
    return (p[..., 0] > x0 - grow) & (p[..., 0] < x1 + grow) & (p[..., 1] > y0 - grow) & (p[..., 1] < y1 + grow)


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
        self.turn_rate = z(ROBOTS)
        self.held, self.held_nec, self.cool = z(ROBOTS, t=int), z(ROBOTS, t=int), z(ROBOTS)
        self.contact = z(ROBOTS, t=bool)
        self.ramp, self.ramp_t, self.flower_cool = z(ROBOTS, t=bool), z(ROBOTS), z(ROBOTS)
        self.ball, self.bstate, self.btime = z(BALLS, 2), z(BALLS, t=int), z(BALLS)
        self.flower_pollen, self.flower_nec = z(4, t=int), z(4, 2, t=int)
        self.flower_top, self.flower_bottom = z(4, t=int), z(4, t=int)   # team of that NECTAR, -1 none
        self.hive_up, self.hive_in, self.hive_nec, self.tips = z(2, t=int), z(2, t=int), z(2, t=int), z(2, t=int)
        self.staged, self.owed, self.entry_cool = z(2, t=int), z(2, t=int), z(2)
        self.pin_t = z(ROBOTS)
        self.t, self.vmax = z(), z(ROBOTS)
        self.ally_skill = z(2)
        self.tip_balls, self.hit_rate = z(t=int), z()
        self.flower_shot = z(ROBOTS, t=bool)
        self.parks = z(ROBOTS, t=bool)
        self.shooting = z(ROBOTS, t=bool)
        self.aim_flower = z(ROBOTS, t=bool)   # scripted robots: shooting at a FLOWER on purpose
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
        self.turn_rate[which] = 0
        self.held[which] = rng.integers(0, FULL + 1, (k, ROBOTS))
        self.held_nec[which] = 0
        self.cool[which] = 0
        self.contact[which] = False
        self.ramp[which] = False
        self.ramp_t[which] = 0
        self.flower_cool[which] = 0
        self.flower_pollen[which] = rng.integers(2, 5, (k, 4))  # AUTO may have taken some
        self.flower_nec[which] = 0
        self.flower_top[which] = -1
        self.flower_bottom[which] = -1
        self.hive_up[which] = rng.choice([-1, 1], (k, 2))
        auto_tip = rng.random((k, 2)) < AUTO_TIP_CHANCE
        # A hive tipped in AUTO spilled its 3 NECTAR, and its human player entered one more.
        self.hive_nec[which] = np.where(auto_tip, 0, CELL_NECTAR)
        self.hive_in[which] = self.hive_nec[which] + rng.integers(0, 3, (k, 2))
        self.staged[which] = np.where(auto_tip, STAGED_NECTAR - 1, STAGED_NECTAR)
        self.tips[which] = 0
        self.owed[which] = 0
        self.entry_cool[which] = 0
        self.pin_t[which] = 0
        self.t[which] = 0
        self.vmax[which] = rng.uniform(40, 65, (k, ROBOTS))
        # Alliances differ a lot (real TELEOP tips per alliance: mean 1.4, top 10% 4.9).
        self.ally_skill[which] = np.exp(rng.normal(0, 0.35, (k, 2)))
        self.ally_skill[which, 1] *= self.opponent_skill
        self.vmax[which, 1] *= np.sqrt(self.ally_skill[which, 0])
        self.vmax[which, 2:] *= np.sqrt(self.ally_skill[which, 1])[:, None]
        self.tip_balls[which] = rng.integers(5, 10, k)  # counting the NECTAR in the cell
        self.hit_rate[which] = rng.uniform(0.5, 0.85, k)
        fs = rng.random((k, ROBOTS)) < FLOWER_SHOT_CHANCE
        fs[:, 0] = OUR_FLOWER_SHOT
        self.flower_shot[which] = fs
        self.parks[which] = rng.random((k, ROBOTS)) < PARK_CHANCE
        self.shooting[which] = False
        self.defender[which] = rng.random(k) < self.defense
        for e in np.nonzero(which)[0]:
            self._place_balls(e, auto_tip[np.searchsorted(np.nonzero(which)[0], e)])

    def _place_balls(self, e, auto_tip):
        """Every element not held, in a cell, flower or the alliance area goes on the floor."""
        rng = self.rng
        balls = np.zeros((BALLS, 2))
        state = np.full(BALLS, AWAY)
        pollen_away = self.held[e].sum() + self.flower_pollen[e].sum() + (self.hive_in[e] - self.hive_nec[e]).sum()
        free = np.arange(int(pollen_away), POLLEN)
        garden = min(len(free), int(rng.integers(0, 9)))
        for g, slot in enumerate(free[:garden]):
            a, b = GARDEN[g % 2]
            balls[slot] = a + (b - a) * ((g // 2) / 3.0)
        balls[free[garden:]] = rng.uniform(12, FIELD - 12, (len(free) - garden, 2))
        state[free] = FLOOR
        for team in range(2):
            slots = np.nonzero(KIND == 1 + team)[0]
            away = int(self.staged[e, team] + self.hive_nec[e, team])
            out = slots[away:]
            if len(out):
                spilled = HIVE_CENTRE[team] + rng.normal(0, 20, (len(out), 2))
                loading = np.array([LOADING[team][0] + LOADING[team][2], LOADING[team][1] + LOADING[team][3]]) / 2
                spilled[-1] = loading + rng.normal(0, 4, 2)  # the one the human player entered
                balls[out] = np.clip(spilled, 12, FIELD - 12)
                state[out] = FLOOR
        self.ball[e], self.bstate[e], self.btime[e] = balls, state, 0

    def up_cell(self, team):
        return CELLS[team][(self.hive_up[:, team] > 0).astype(int)]

    def shoot_spot(self, team):
        return SPOTS[team][(self.hive_up[:, team] > 0).astype(int)]

    def endgame(self):
        return (MATCH_S - self.t) <= ENDGAME_S

    def pickable(self, r):
        """Floor elements robot r may take: POLLEN and its own NECTAR (G408). Our robot (r 0)
        has no NECTAR intake, so it takes POLLEN only."""
        ok = (KIND == 0) if (r == 0 and not OUR_NECTAR_INTAKE) else ((KIND == 0) | (KIND == 1 + TEAM[r]))
        return (self.bstate == FLOOR) & ok[None]

    # ---------- scripted robots ----------
    def scripted(self, r):
        """CycleBrain.java for robot r, plus FLOWER NECTAR in the endgame and parking at the end:
        target, heading, intake, shoot, ramp."""
        team = TEAM[r]
        p = self.pos[:, r]
        d = np.linalg.norm(self.ball - p[:, None], axis=-1)
        d[~self.pickable(r)] = np.inf
        nearest = self.ball[np.arange(self.n), d.argmin(1)]
        has_ball = np.isfinite(d.min(1))
        spot = self.shoot_spot(team)
        at_spot = np.linalg.norm(spot - p, axis=1) < 6
        self.shooting[:, r] |= (self.held[:, r] >= FULL) & at_spot
        self.shooting[:, r] &= self.held[:, r] > 0
        going = (self.held[:, r] >= FULL) & ~self.shooting[:, r]
        target = np.where(going[:, None], spot, np.where(has_ball[:, None], nearest, p))
        target = np.where(self.shooting[:, r][:, None], p, target)
        to = target - p
        face = np.where(np.linalg.norm(to, axis=1) > 2, np.arctan2(to[:, 1], to[:, 0]), self.head[:, r])
        intake = ~going & ~self.shooting[:, r]
        shoot = self.shooting[:, r].copy()

        # Endgame: with NECTAR and a robot that can, claim a FLOWER the other side owns or nobody does.
        fl = self.endgame() & self.flower_shot[:, r] & (self.held_nec[:, r] > 0)
        dist_f = np.linalg.norm(FLOWER_TOP[None] - p[:, None], axis=-1)
        dist_f[self.flower_top == team] = np.inf
        k = dist_f.argmin(1)
        fl &= np.isfinite(dist_f.min(1))
        top = FLOWER_TOP[k]
        away = (p - top) / np.maximum(np.linalg.norm(p - top, axis=1, keepdims=True), 1e-6)
        stand = np.clip(top + 25 * away, 15, FIELD - 15)
        there = np.linalg.norm(stand - p, axis=1) < 6
        target = np.where(fl[:, None], stand, target)
        face = np.where(fl, np.arctan2(top[:, 1] - p[:, 1], top[:, 0] - p[:, 0]), face)
        intake &= ~fl
        shoot = np.where(fl, there, shoot)
        self.aim_flower[:, r] = fl

        if r >= 2:  # a defender sits between us and our shooting spot
            block = 0.5 * (self.pos[:, 0] + self.shoot_spot(0))
            target = np.where(self.defender[:, None], block, target)
        park = ((MATCH_S - self.t) < 8) & self.parks[:, r]
        spot = PARTNER_PARK[team] if r % 2 else PARK_SPOTS[team]  # robots 1 and 3 are partners
        target = np.where(park[:, None], spot, target)
        intake &= ~park
        return target, face, intake, shoot, np.zeros(self.n, bool)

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
        # RobotAvoidance.ballsFor: POLLEN and our own NECTAR; the other side's NECTAR is left out.
        seen = self.pickable(0) & (fwd > 0) & (np.abs(np.arctan2(left, fwd)) < CAMERA_HALF_FOV) \
            & (dist < CAMERA_RANGE) & ((rng.random((n, BALLS)) > 0.1) | (not self.noise))
        order = np.argsort(np.where(seen, dist, np.inf), axis=1)[:, :4]
        rows = np.arange(n)[:, None]
        ok = seen[rows, order]
        nectar = (KIND[order] > 0).astype(float)
        f[:, 10:26] = np.stack([fwd[rows, order] / 72, left[rows, order] / 72,
                                nectar, np.ones((n, 4))], axis=-1).reshape(n, 16) \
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
        # CompTeleOpBase.parkForTheEnd: in the last ROBOT_PARK_LEFT_S the robot drives itself to park.
        end = (MATCH_S - self.t) <= ROBOT_PARK_LEFT_S + 1e-9
        targets[end, 0] = self.safe_target(park_route(self.pos[:, 0]))[end]
        intake[end, 0] = shoot[end, 0] = ramp[end, 0] = False
        for r in range(1, ROBOTS):
            targets[:, r], faces[:, r], intake[:, r], shoot[:, r], ramp[:, r] = self.scripted(r)

        before = self.tips.copy()
        pts = np.zeros((n, 2))       # points each alliance earned this step
        fouls = np.zeros((n, 2))     # foul points each alliance gave away this step
        new_contact = np.zeros((n, ROBOTS), bool)
        collected, flowered, scored, wasted = (np.zeros((n, ROBOTS), int) for _ in range(4))
        h0 = self.head[:, 0].copy()
        park_d0 = np.linalg.norm(self.pos[:, 0] - PARK_SPOTS[0], axis=1)
        for _ in range(SUBSTEPS):
            dt = DT / SUBSTEPS
            self.set_ramp(ramp, dt)
            self.move(targets, faces, dt)
            started, rammed = self.collide()
            new_contact |= started
            for r in range(ROBOTS):
                fouls[:, TEAM[r]] += FOUL * rammed[:, r]
            fouls += self.pins(dt)
            collected += self.ground_intake(intake)
            flowered += self.flower_intake(intake, dt)
            s, w, early = self.do_shoot(shoot, dt)
            scored += s
            wasted += w
            fouls += early
            self.land(dt)
            self.human_player(dt)
        self.omega = wrap(self.head[:, 0] - h0) / DT
        self.t += DT

        team_tips = self.tips - before
        pts += TIP * team_tips
        pts += fouls[:, ::-1]        # a foul's points go to the other alliance
        done = self.t >= MATCH_S - 1e-9
        end, parked = self.final_score()
        pts += np.where(done[:, None], end, 0)
        parked &= done
        closing = (MATCH_S - self.t) < PARK_WINDOW_S
        park_d1 = np.linalg.norm(self.pos[:, 0] - PARK_SPOTS[0], axis=1)
        reward = (pts[:, 0] - OPP_WEIGHT * pts[:, 1]
                  + 3 * scored[:, 0] + 0.3 * collected[:, 0] + 0.6 * flowered[:, 0]
                  - 2 * new_contact[:, 0] - 0.5 * wasted[:, 0]
                  + PARK_PULL * closing * (park_d0 - park_d1) + PARK_BONUS * parked)
        info = {"tips": team_tips[:, 0], "scored": scored[:, 0], "contacts": new_contact[:, 0],
                "opp_tips": team_tips[:, 1], "flower": flowered[:, 0], "parked": parked,
                "points": pts[:, 0], "opp_points": pts[:, 1], "fouls": fouls[:, 0],
                "win": done & (self._red_total + pts[:, 0] > self._blue_total + pts[:, 1])}
        self._red_total = np.where(done, 0, self._red_total + pts[:, 0])
        self._blue_total = np.where(done, 0, self._blue_total + pts[:, 1])
        self.reset(done)
        return self.observe(), reward, done, info

    _red_total = 0.0
    _blue_total = 0.0

    def final_score(self):
        """End-of-match points per alliance (Table 10-2), and whether our robot parked."""
        n = self.n
        end = np.zeros((n, 2))
        parked_any = np.zeros(n, bool)
        for r in range(ROBOTS):
            team = TEAM[r]
            pk = in_box(self.pos[:, r], LOADING[team], PARK_OVERLAP)
            end[:, team] += PARK * pk
            if r == 0:
                parked_any = pk
        end += CELL_BALL * self.hive_in
        on_floor = self.bstate == FLOOR
        for team in range(2):
            end[:, team] += GARDEN_BALL * (on_floor & in_box(self.ball, GARDEN_ZONE[team])).sum(1)
            in_flower = self.flower_pollen + self.flower_nec.sum(-1)
            end[:, team] += FLOWER_BALL * np.where(self.flower_top == team, in_flower, 0).sum(1)
            end[:, team] += BOTTOM_NECTAR * (self.flower_bottom == team).sum(1)
        return end, parked_any

    def human_player(self, dt):
        """G426/G427: one NECTAR per TIP, all of it with 60 s left, through the LOADING ZONE."""
        self.entry_cool = np.maximum(0, self.entry_cool - dt)
        late = self.endgame()
        for team in range(2):
            self.owed[:, team] = np.where(late, self.staged[:, team], self.owed[:, team])
            go = (self.owed[:, team] > 0) & (self.entry_cool[:, team] <= 0)
            x0, y0, x1, y1 = LOADING[team]
            for e in np.nonzero(go)[0]:
                spot = np.array([self.rng.uniform(x0 + 2, x1 - 2), self.rng.uniform(y0 + 2, y1 - 2)])
                self.launch([e], [spot], 1.0, 0.5, 1 + team)
            self.staged[go, team] -= 1
            self.owed[go, team] -= 1
            self.entry_cool[go, team] = HUMAN_ENTRY_S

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
        """Pushes robots out of walls, structures and each other. Returns where a bump starts,
        and where a robot hits a HIVE frame fast enough to count as ramming it (G417)."""
        touch = np.zeros(self.pos.shape[:2], bool)
        rammed = np.zeros(self.pos.shape[:2], bool)
        lo, hi = R_COLLIDE, FIELD - R_COLLIDE
        touch |= ((self.pos < lo) | (self.pos > hi)).any(-1)
        self.pos = np.clip(self.pos, lo, hi)
        for i, (x0, y0, x1, y1) in enumerate(STRUCTURES):
            near = np.stack([np.clip(self.pos[..., 0], x0, x1), np.clip(self.pos[..., 1], y0, y1)], -1)
            d = self.pos - near
            dist = np.linalg.norm(d, axis=-1)
            hit = dist < R_COLLIDE
            push = (R_COLLIDE - dist) / np.maximum(dist, 1e-6)
            self.pos += np.where(hit[..., None], d * push[..., None], 0)
            touch |= hit
            if i < HIVE_FRAMES:  # head-on and fast, not an accidental brush (G417 G)
                into = -(self.vel * d).sum(-1) / np.maximum(dist, 1e-6)
                rammed |= hit & ~self.contact & (into > HIVE_RAM_SPEED)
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
        return started, rammed

    def pins(self, dt):
        """G421: pushing an opponent that cannot get away (against a wall or structure) for over
        3 s is a MAJOR FOUL, and another every 3 s it goes on. Returns foul points per alliance."""
        fouls = np.zeros((self.n, 2))
        pinning = np.zeros((self.n, ROBOTS), bool)
        for a in range(ROBOTS):
            for b in range(ROBOTS):
                if TEAM[a] == TEAM[b]:
                    continue
                d = self.pos[:, b] - self.pos[:, a]
                dist = np.linalg.norm(d, axis=1)
                u = d / np.maximum(dist, 1e-6)[:, None]
                pushing = (dist < 2 * R_COLLIDE + 1) & ((self.vel[:, a] * u).sum(1) > 3.0)
                stuck = np.linalg.norm(self.vel[:, b], axis=1) < 5
                behind = self.pos[:, b] + u * (R_COLLIDE + 3)  # just past b, away from a
                trapped = ((behind < 0) | (behind > FIELD)).any(1)
                for box in STRUCTURES:
                    trapped |= in_box(behind, box)
                pinning[:, a] |= pushing & stuck & trapped
        before = np.floor(self.pin_t / PIN_S)
        self.pin_t = np.where(pinning, self.pin_t + dt, 0)
        new = np.floor(self.pin_t / PIN_S) > before
        for a in range(ROBOTS):
            fouls[:, TEAM[a]] += FOUL * (new[:, a] & pinning[:, a])
        return fouls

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
            can = self.pickable(r) & (dist < INTAKE_REACH) & (ang < INTAKE_HALF_ANGLE)
            can &= (intake[:, r] & (self.held[:, r] < FULL))[:, None]
            take = can.any(1)
            idx = np.where(can, dist, np.inf).argmin(1)
            self.bstate[rows[take], idx[take]] = AWAY
            self.held[take, r] += 1
            self.held_nec[take, r] += KIND[idx[take]] > 0
            got[:, r] = take
        return got

    def flower_intake(self, intake, dt):
        """Ramp down for 0.7 s, facing a flower, front at its bottom opening, creeping: a POLLEN
        comes out every 0.5 s while the flower has any (G418: never NECTAR)."""
        got = np.zeros((self.n, ROBOTS), int)
        self.flower_cool = np.maximum(0, self.flower_cool - dt)
        rows = np.arange(self.n)
        for r in range(ROBOTS):
            front = self.pos[:, r] + FRONT_IN * np.stack([np.cos(self.head[:, r]), np.sin(self.head[:, r])], 1)
            d = np.linalg.norm(front[:, None] - FLOWER_SPOT[None], axis=-1)
            facing = np.abs(wrap(self.head[:, r][:, None] - FLOWER_FACING[None])) < FLOWER_FACE
            close = np.where((d < FLOWER_REACH) & facing, d, np.inf)
            which = close.argmin(1)
            ok = np.isfinite(close.min(1))
            ok &= intake[:, r] & (self.ramp_t[:, r] >= RAMP_LOWER_S) & (self.held[:, r] < FULL)
            ok &= np.linalg.norm(self.vel[:, r], axis=1) < FLOWER_SPEED
            ok &= self.flower_cool[:, r] <= 0
            ok &= self.flower_pollen[rows, which] > 0
            self.flower_pollen[rows[ok], which[ok]] -= 1
            self.held[ok, r] += 1
            self.flower_cool[ok, r] = FLOWER_EVERY_S
            got[:, r] = ok
        return got

    def launch(self, e_idx, where, spread, flight_s, kind=0):
        """Puts one AWAY element of this kind per listed match into the air, landing near where."""
        for e, (x, y) in zip(e_idx, where):
            slots = np.nonzero((self.bstate[e] == AWAY) & (KIND == kind))[0]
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
        """A robot facing a FLOWER top within reach (and able to) shoots into it; otherwise at its
        up CELL. Shots go in by range, speed and turning. A miss lands nearby. Enough in the up
        cell tips the hive and spills it. Returns scored, wasted, and foul points per alliance."""
        n = self.n
        rows = np.arange(n)
        scored = np.zeros((n, ROBOTS), int)
        wasted = np.zeros((n, ROBOTS), int)
        fouls = np.zeros((n, 2))
        self.cool = np.maximum(0, self.cool - dt)
        for r in range(ROBOTS):
            team = TEAM[r]
            fire = shoot[:, r] & (self.held[:, r] > 0) & (self.cool[:, r] <= 0)
            is_nec = self.rng.random(n) * np.maximum(self.held[:, r], 1) < self.held_nec[:, r]
            kind = np.where(is_nec, 1 + team, 0)
            speed = np.linalg.norm(self.vel[:, r], axis=1)
            steady = self.hit_rate * np.exp(-speed / 45) * np.exp(-np.abs(self.turn_rate[:, r]) / 3)
            if r >= 1:  # partner and opponents: their alliance's skill
                steady = np.minimum(1, steady * np.sqrt(self.ally_skill[:, TEAM[r]]))
            # Which FLOWER (if any) is in front of us.
            to_f = FLOWER_TOP[None] - self.pos[:, r][:, None]
            dist_f = np.linalg.norm(to_f, axis=-1)
            face_f = np.abs(wrap(np.arctan2(to_f[..., 1], to_f[..., 0]) - self.head[:, r][:, None])) < FLOWER_SHOT_FACE
            aim_f = np.where(face_f & (dist_f > FLOWER_SHOT_MIN) & (dist_f < FLOWER_SHOT_MAX), dist_f, np.inf)
            k = aim_f.argmin(1)
            # Ours aims by facing a FLOWER in range; scripted robots only when they mean to.
            meant = np.ones(n, bool) if r == 0 else self.aim_flower[:, r]
            at_flower = self.flower_shot[:, r] & meant & np.isfinite(aim_f.min(1))
            dist = np.linalg.norm(self.up_cell(team) - self.pos[:, r], axis=1)
            in_range = (dist >= SHOT_MIN) & (dist <= SHOT_MAX)
            p_hit = np.where(at_flower, 0.8 * steady, steady * in_range)
            hit = fire & (self.rng.random(n) < p_hit)
            miss = fire & ~hit
            self.held[fire, r] -= 1
            self.held_nec[fire & is_nec, r] -= 1
            self.cool[fire, r] = SHOT_COOLDOWN
            wasted[:, r] = fire & ~in_range & ~at_flower
            for kd in (0, 1 + team):
                m = miss & (kind == kd)
                where = np.where(at_flower[m][:, None], FLOWER_TOP[k[m]], HIVE_CENTRE[team][None])
                self.launch(np.nonzero(m)[0], where, 18, 1.0, kd)
            # Into a FLOWER.
            fh = hit & at_flower
            self.flower_pollen[rows[fh & ~is_nec], k[fh & ~is_nec]] += 1
            fn = fh & is_nec
            self.flower_nec[rows[fn], k[fn], team] += 1
            self.flower_top[rows[fn], k[fn]] = team
            first = fn & (self.flower_bottom[rows, k] < 0)
            self.flower_bottom[rows[first], k[first]] = team
            fouls[:, team] += FOUL * (fn & ~self.endgame())  # G410
            # Into the up CELL.
            hh = hit & ~at_flower
            scored[:, r] = hh
            self.hive_in[:, team] += hh
            self.hive_nec[:, team] += hh & is_nec
            tip = self.hive_in[:, team] >= self.tip_balls
            for e in np.nonzero(tip)[0]:
                nec = int(self.hive_nec[e, team])
                pol = int(self.hive_in[e, team]) - nec
                self.launch([e] * pol, [HIVE_CENTRE[team]] * pol, 20, 1.5, 0)
                self.launch([e] * nec, [HIVE_CENTRE[team]] * nec, 20, 1.5, 1 + team)
            self.hive_up[tip, team] *= -1
            self.hive_in[tip, team] = 0
            self.hive_nec[tip, team] = 0
            self.tips[tip, team] += 1
            self.owed[tip, team] = np.minimum(self.owed[tip, team] + 1, self.staged[tip, team])
        return scored, wasted, fouls

    def ball_count(self):
        """Every element (40 POLLEN, 16 NECTAR), wherever it is: should always be 56."""
        return ((self.bstate != AWAY).sum(1) + self.held.sum(1) + self.flower_pollen.sum(1)
                + self.flower_nec.sum((1, 2)) + self.hive_in.sum(1) + self.staged.sum(1))


def scripted_action(field):
    """Our robot driven by the scripted cycle, as network-style outputs (for comparison)."""
    target, face, intake, shoot, ramp = field.scripted(0)
    move = (target - field.pos[:, 0]) / MOVE_SCALE
    turn = wrap(face - field.head[:, 0]) / np.pi
    b = lambda x: np.where(x, 5.0, -5.0)
    return np.column_stack([move, turn, b(intake), b(shoot), b(ramp)])


PARK_SPOT = PARK_SPOTS[0]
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
        ok = (field.flower_pollen[:, k] > 0) & (dist < best_d)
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
