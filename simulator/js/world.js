/**
 * The pretend robot and field: how the robot drives, how balls roll and bounce, what the intake
 * catches. Nothing in here is the robot's code. Positions are true ones; the robot's code is
 * handed the position its odometry believes, which drifts away from the truth if drift is on.
 */
import {BALL_RADIUS, CENTER, FIELD, ROBOT} from './config.js';
import {BallLocator, ieeeRemainder, toDegrees, toRadians} from './logic.js';

const ROLL_SLOWDOWN = 14;   // in/s² on foam tiles
const WALL_BOUNCE = 0.45;
const BALL_BOUNCE = 0.8;
const TURN_GAIN = 8;        // deg/s of turning asked for per degree off
const FIRST_SHOT_SECONDS = 0.4;
const GARDEN_REFILL_SECONDS = 0.4;
const FLOWER_NEAR = 3;      // inches from its pickup point the robot has to be for a flower to give balls
const CORNER_SPEED = 12;     // in/s through a right-angle corner of a path
const NEAR_END = 5;          // inches from the end of a path where the robot just drives at the end point
const STALL_SECONDS = 0.4;
const EDGE_POINTS = [[1, 1], [1, 0], [1, -1], [0, 1], [0, -1], [-1, 1], [-1, 0], [-1, -1]];

export class World {
    constructor(settings, random, obstacles, alliance, capacity) {
        this.settings = settings;
        this.random = random;
        this.solids = obstacles.filter(o => o.solid);
        this.alliance = alliance;
        this.capacity = capacity;
        this.robot = {x: 0, y: 0, heading: 90, vx: 0, vy: 0, turnRate: 0}; // degrees and degrees/s
        this.drift = {x: 0, y: 0};
        this.driftDirection = random.between(0, 2 * Math.PI);
        this.balls = [];
        this.holding = 0;
        this.mostHeld = 0;
        this.scored = 0;
        this.shots = 0;
        this.pickups = 0;
        this.bumps = 0;
        this.theirBallsTouched = 0;
        this.intakeOn = false;
        this.triggerOn = false;
        this.shotClock = 0;
        this.firstShot = true;
        this.mode = 'idle'; // idle, follow, hold or manual
        this.path = null;
        this.holdPose = null;
        this.sticks = {forward: 0, left: 0, turnLeft: 0};
        this.stepSeconds = 0;
        this.isTouchingSolid = false;
        this.garden = {name: 'garden', spot: null, left: 0, emptySince: 0};
        this.flowers = []; // {name, spot, at, left, emptySince}: gives balls only while the robot is at `at`
        this.time = 0;
        this.follower = {
            pose: () => this.believedPose(),
            follow: path => { this.mode = 'follow'; this.path = {...path, segment: 0, stalledFor: 0}; },
            hold: pose => { this.mode = 'hold'; this.holdPose = pose; },
            stop: () => { this.mode = 'idle'; },
            isBusy: () => this.mode === 'follow',
        };
    }

    believedPose() {
        return {x: this.robot.x + this.drift.x, y: this.robot.y + this.drift.y, heading: toRadians(this.robot.heading)};
    }

    place(pose) {
        Object.assign(this.robot, {x: pose.x, y: pose.y, heading: toDegrees(pose.heading), vx: 0, vy: 0, turnRate: 0});
    }

    addBall(x, y, vx = 0, vy = 0, isStuck = false) {
        this.balls.push({x, y, vx, vy, isStuck, cooldown: 0, touchedOnTheirHalf: false});
    }

    /** Sticks as Pedro takes them: forward, left and turn-left, each -1 to 1. */
    driveManually(forward, left, turnLeft) {
        this.mode = 'manual';
        this.sticks = {forward, left, turnLeft};
    }

    step(dt) {
        this.time += dt;
        this.stepSeconds = dt;
        const before = {x: this.robot.x, y: this.robot.y};
        this.moveRobot(dt);
        this.keepRobotOnField();
        this.shoot(dt);
        this.refill(this.garden, true);
        for (const flower of this.flowers) {
            this.refill(flower, Math.hypot(this.robot.x - flower.at.x, this.robot.y - flower.at.y) < FLOWER_NEAR);
        }
        this.moveBalls(dt);
        const travelled = Math.hypot(this.robot.x - before.x, this.robot.y - before.y);
        const growth = travelled * this.settings.drift / 100;
        this.drift.x += growth * Math.cos(this.driftDirection);
        this.drift.y += growth * Math.sin(this.driftDirection);
    }

    // ---- driving ----

    moveRobot(dt) {
        const robot = this.robot;
        const wanted = this.wantedMotion();
        const limit = this.settings.acceleration * dt;
        const dvx = wanted.vx - robot.vx;
        const dvy = wanted.vy - robot.vy;
        const change = Math.hypot(dvx, dvy);
        const part = change > limit ? limit / change : 1;
        robot.vx += dvx * part;
        robot.vy += dvy * part;
        const turnLimit = 4 * this.settings.turnSpeed * dt;
        robot.turnRate += Math.max(-turnLimit, Math.min(turnLimit, wanted.turnRate - robot.turnRate));
        robot.x += robot.vx * dt;
        robot.y += robot.vy * dt;
        robot.heading = ieeeRemainder(robot.heading + robot.turnRate * dt, 360);
    }

    wantedMotion() {
        if (this.mode === 'follow') {
            return this.followPath();
        }
        if (this.mode === 'hold') {
            return this.driveToward(this.holdPose, toDegrees(this.holdPose.heading));
        }
        if (this.mode === 'manual') {
            return this.manualMotion();
        }
        return {vx: 0, vy: 0, turnRate: 0};
    }

    manualMotion() {
        const {forward, left, turnLeft} = this.sticks;
        const angle = toRadians(this.settings.fieldCentric ? 90 : this.robot.heading); // 90 = up the screen
        const vf = forward * this.settings.forwardSpeed;
        const vl = left * this.settings.strafeSpeed;
        const vx = vf * Math.cos(angle) - vl * Math.sin(angle);
        const vy = vf * Math.sin(angle) + vl * Math.cos(angle);
        const speed = Math.hypot(vx, vy);
        const most = speed > 0 ? this.topSpeed(vx / speed, vy / speed) : 0;
        const scale = speed > most ? most / speed : 1;
        return {vx: vx * scale, vy: vy * scale, turnRate: turnLeft * this.settings.turnSpeed * 0.8};
    }

    /** A mecanum drive is slower sideways than forward. */
    topSpeed(dirX, dirY) {
        const angle = Math.atan2(dirY, dirX) - toRadians(this.robot.heading);
        return 1 / Math.hypot(Math.cos(angle) / this.settings.forwardSpeed, Math.sin(angle) / this.settings.strafeSpeed);
    }

    turnToward(headingDegrees) {
        const off = ieeeRemainder(headingDegrees - this.robot.heading, 360);
        return Math.max(-this.settings.turnSpeed, Math.min(this.settings.turnSpeed, TURN_GAIN * off));
    }

    /** Heads for a point, slowing so it can stop there. */
    driveToward(point, headingDegrees) {
        const here = this.believedPose();
        const dx = point.x - here.x;
        const dy = point.y - here.y;
        const distance = Math.hypot(dx, dy);
        if (distance < 0.05) {
            return {vx: 0, vy: 0, turnRate: this.turnToward(headingDegrees)};
        }
        const canStopFrom = Math.sqrt(2 * 0.8 * this.settings.acceleration * distance);
        const speed = Math.min(this.topSpeed(dx / distance, dy / distance), canStopFrom);
        return {vx: dx / distance * speed, vy: dy / distance * speed, turnRate: this.turnToward(headingDegrees)};
    }

    followPath() {
        const path = this.path;
        const here = this.believedPose();
        const points = path.points;
        const last = points.length - 1;
        let part = 0;
        for (;;) {
            const a = points[path.segment];
            const b = points[path.segment + 1];
            const lengthSquared = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2;
            part = lengthSquared === 0 ? 1
                : ((here.x - a[0]) * (b[0] - a[0]) + (here.y - a[1]) * (b[1] - a[1])) / lengthSquared;
            if (part < 1 || path.segment >= last - 1) {
                break;
            }
            path.segment++;
        }
        part = Math.max(0, Math.min(1, part));
        const a = points[path.segment];
        const b = points[path.segment + 1];
        const onPath = [a[0] + part * (b[0] - a[0]), a[1] + part * (b[1] - a[1])];

        // Slow enough to stop at the end, and to take each corner still to come
        const braking = 2 * 0.8 * this.settings.acceleration;
        let ahead = Math.hypot(b[0] - onPath[0], b[1] - onPath[1]);
        let speed = Infinity;
        for (let i = path.segment + 1; i < last; i++) {
            const turn = Math.abs(ieeeRemainder(direction(points[i], points[i + 1]) - direction(points[i - 1], points[i]), 360));
            const cornerSpeed = Math.max(CORNER_SPEED, this.settings.forwardSpeed * Math.cos(toRadians(Math.min(90, turn))) ** 2);
            speed = Math.min(speed, Math.sqrt(cornerSpeed ** 2 + braking * ahead));
            ahead += Math.hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1]);
        }
        speed = Math.min(speed, Math.sqrt(braking * ahead));

        const done = path.length > 0 ? 1 - ahead / path.length : 1;
        const heading = path.startHeading + ieeeRemainder(path.endHeading - path.startHeading, 360) * Math.max(0, Math.min(1, done));
        const end = points[last];
        const toEnd = Math.hypot(end[0] - here.x, end[1] - here.y);
        const moving = Math.hypot(this.robot.vx, this.robot.vy);
        const isNearEnd = path.segment >= last - 1 && toEnd < NEAR_END;
        path.stalledFor = moving < 1 ? (path.stalledFor ?? 0) + this.stepSeconds : 0;
        const isFacing = Math.abs(ieeeRemainder(path.endHeading - this.robot.heading, 360)) < 4;
        if (isNearEnd && toEnd < 0.7 && moving < 5 && isFacing) {
            this.follower.hold({x: end[0], y: end[1], heading: toRadians(path.endHeading)});
        } else if (isNearEnd && path.stalledFor > STALL_SECONDS) {
            // Pressed against a wall just short of the end: stop pushing, as a real follower's end tolerance would
            this.follower.hold({x: here.x, y: here.y, heading: toRadians(path.endHeading)});
        }
        if (isNearEnd) {
            return this.driveToward({x: end[0], y: end[1]}, heading);
        }
        // Aim a little way down the path, which also pulls the robot back onto it
        const aim = this.pointAhead(onPath, Math.max(3, Math.min(8, 0.12 * moving)));
        const dx = aim[0] - here.x;
        const dy = aim[1] - here.y;
        const distance = Math.hypot(dx, dy);
        if (distance < 0.05) {
            return {vx: 0, vy: 0, turnRate: this.turnToward(heading)};
        }
        speed = Math.min(speed, this.topSpeed(dx / distance, dy / distance));
        return {vx: dx / distance * speed, vy: dy / distance * speed, turnRate: this.turnToward(heading)};
    }

    /** The point this many inches further along the path than a point on its current segment. */
    pointAhead(onPath, inches) {
        const points = this.path.points;
        let from = onPath;
        let left = inches;
        for (let i = this.path.segment + 1; i < points.length; i++) {
            const length = Math.hypot(points[i][0] - from[0], points[i][1] - from[1]);
            if (length >= left && length > 0) {
                return [from[0] + (points[i][0] - from[0]) * left / length, from[1] + (points[i][1] - from[1]) * left / length];
            }
            left -= length;
            from = points[i];
        }
        return points[points.length - 1];
    }

    corners() {
        const {front, rear, left, right} = ROBOT;
        return [[front, left], [front, right], [rear, right], [rear, left]]
            .map(corner => BallLocator.toField(corner, this.robot.x, this.robot.y, this.robot.heading));
    }

    keepRobotOnField() {
        const robot = this.robot;
        for (const [x, y] of this.corners()) {
            const pushX = x < 0 ? -x : x > FIELD ? FIELD - x : 0;
            const pushY = y < 0 ? -y : y > FIELD ? FIELD - y : 0;
            if (pushX !== 0 || pushY !== 0) {
                robot.x += pushX;
                robot.y += pushY;
                robot.vx = pushX !== 0 ? 0 : robot.vx;
                robot.vy = pushY !== 0 ? 0 : robot.vy;
            }
        }
        const {front, rear, left, right} = ROBOT;
        const midForward = (front + rear) / 2;
        const midLeft = (left + right) / 2;
        let isTouching = false;
        for (const [f, l] of EDGE_POINTS) {
            const local = [midForward + f * (front - rear) / 2, midLeft + l * (left - right) / 2];
            const [x, y] = BallLocator.toField(local, robot.x, robot.y, robot.heading);
            for (const o of this.solids) {
                if (x <= o.x || x >= o.x + o.w || y <= o.y || y >= o.y + o.h) {
                    continue;
                }
                // Only back out the way the robot came in: its centre is still outside that face.
                // (The nearest face alone lets a corner pass through a wall this thin.)
                const pushes = [
                    robot.x < o.x ? [o.x - x, 0] : null, robot.x > o.x + o.w ? [o.x + o.w - x, 0] : null,
                    robot.y < o.y ? [0, o.y - y] : null, robot.y > o.y + o.h ? [0, o.y + o.h - y] : null,
                ].filter(Boolean);
                if (pushes.length === 0) {
                    continue;
                }
                const [px, py] = pushes.reduce((best, p) => (Math.hypot(...p) < Math.hypot(...best) ? p : best));
                robot.x += px;
                robot.y += py;
                robot.vx = px !== 0 ? 0 : robot.vx;
                robot.vy = py !== 0 ? 0 : robot.vy;
                isTouching = true;
            }
        }
        this.bumps += isTouching && !this.isTouchingSolid ? 1 : 0;
        this.isTouchingSolid = isTouching;
    }

    // ---- shooting and the garden ----

    shoot(dt) {
        if (!this.triggerOn || this.holding === 0) {
            this.shotClock = 0;
            this.firstShot = true;
            return;
        }
        this.shotClock += dt;
        if (this.shotClock >= (this.firstShot ? FIRST_SHOT_SECONDS : this.settings.shotSeconds)) {
            this.shotClock = 0;
            this.firstShot = false;
            this.holding--;
            this.shots++;
            this.scored += this.random() * 100 < this.settings.shotAccuracy ? 1 : 0;
        }
    }

    /** Puts the source's next ball on its spot, a moment after the last one was taken. A guess at both. */
    refill(source, isGiving) {
        if (source.spot === null || source.left <= 0) {
            return;
        }
        const isTaken = !this.balls.some(ball => Math.hypot(ball.x - source.spot[0], ball.y - source.spot[1]) < 5);
        if (!isTaken || !isGiving) {
            source.emptySince = this.time;
        } else if (this.time - source.emptySince >= GARDEN_REFILL_SECONDS) {
            this.addBall(source.spot[0], source.spot[1]);
            source.left--;
            source.emptySince = this.time;
        }
    }

    // ---- balls ----

    moveBalls(dt) {
        for (const ball of this.balls) {
            ball.cooldown = Math.max(0, ball.cooldown - dt);
            const speed = Math.hypot(ball.vx, ball.vy);
            const slower = Math.max(0, speed - ROLL_SLOWDOWN * dt);
            ball.vx = speed > 0 ? ball.vx * slower / speed : 0;
            ball.vy = speed > 0 ? ball.vy * slower / speed : 0;
            ball.x += ball.vx * dt;
            ball.y += ball.vy * dt;
            this.bounceOffWalls(ball);
            this.solids.forEach(solid => this.bounceOffSolid(ball, solid));
        }
        for (let i = 0; i < this.balls.length; i++) {
            for (let j = i + 1; j < this.balls.length; j++) {
                bounceBalls(this.balls[i], this.balls[j]);
            }
        }
        this.balls = this.balls.filter(ball => !this.meetRobot(ball));
    }

    bounceOffWalls(ball) {
        for (const axis of ['x', 'y']) {
            const speed = axis === 'x' ? 'vx' : 'vy';
            if (ball[axis] < BALL_RADIUS) {
                ball[axis] = BALL_RADIUS;
                ball[speed] = Math.abs(ball[speed]) * WALL_BOUNCE;
            } else if (ball[axis] > FIELD - BALL_RADIUS) {
                ball[axis] = FIELD - BALL_RADIUS;
                ball[speed] = -Math.abs(ball[speed]) * WALL_BOUNCE;
            }
        }
    }

    bounceOffSolid(ball, o) {
        const nearX = Math.max(o.x, Math.min(o.x + o.w, ball.x));
        const nearY = Math.max(o.y, Math.min(o.y + o.h, ball.y));
        const distance = Math.hypot(ball.x - nearX, ball.y - nearY);
        if (distance >= BALL_RADIUS) {
            return;
        }
        // Straight out of the nearest face, or toward the nearest edge if the centre is inside
        let nx = (ball.x - nearX) / (distance || 1);
        let ny = (ball.y - nearY) / (distance || 1);
        if (distance === 0) {
            const toEdges = [[o.x - ball.x, -1, 0], [o.x + o.w - ball.x, 1, 0], [o.y - ball.y, 0, -1], [o.y + o.h - ball.y, 0, 1]];
            [, nx, ny] = toEdges.reduce((best, edge) => (Math.abs(edge[0]) < Math.abs(best[0]) ? edge : best));
        }
        ball.x = nearX + nx * BALL_RADIUS;
        ball.y = nearY + ny * BALL_RADIUS;
        const into = ball.vx * nx + ball.vy * ny;
        if (into < 0) {
            ball.vx -= (1 + WALL_BOUNCE) * into * nx;
            ball.vy -= (1 + WALL_BOUNCE) * into * ny;
        }
    }

    /** Pushes the ball out of the robot, or takes it in. @return true if the intake took it */
    meetRobot(ball) {
        const robot = this.robot;
        const [forward, left] = BallLocator.fromField(ball.x, ball.y, robot.x, robot.y, robot.heading);
        const isInMouth = Math.abs(left) < ROBOT.intakeHalfWidth;
        const roller = ROBOT.intakeReach + ROBOT.rollerReach;
        const front = isInMouth ? roller - BALL_RADIUS : ROBOT.front;
        const depths = [
            [front + BALL_RADIUS - forward, 1, 0],
            [forward - (ROBOT.rear - BALL_RADIUS), -1, 0],
            [ROBOT.left + BALL_RADIUS - left, 0, 1],
            [left - (ROBOT.right - BALL_RADIUS), 0, -1],
        ];
        const isTouching = depths.every(depth => depth[0] > 0);
        const isAtRoller = isInMouth && forward <= roller && forward > 0;
        if (isAtRoller && this.intakeOn && this.holding < this.capacity && !ball.isStuck && ball.cooldown === 0) {
            if (this.random() * 100 < this.settings.pickupChance) {
                this.holding++;
                this.pickups++;
                this.mostHeld = Math.max(this.mostHeld, this.holding);
                return true;
            }
            ball.cooldown = 0.8; // fumbled: it pops back out
            const angle = toRadians(robot.heading);
            ball.vx = robot.vx + 25 * Math.cos(angle);
            ball.vy = robot.vy + 25 * Math.sin(angle);
        }
        if (!isTouching) {
            return false;
        }
        const [depth, outForward, outLeft] = isInMouth ? depths[0]
            : depths.reduce((best, d) => (d[0] < best[0] ? d : best));
        const angle = toRadians(robot.heading);
        const nx = outForward * Math.cos(angle) - outLeft * Math.sin(angle);
        const ny = outForward * Math.sin(angle) + outLeft * Math.cos(angle);
        ball.x += nx * depth;
        ball.y += ny * depth;
        const spin = toRadians(robot.turnRate);
        const surfaceVx = robot.vx - spin * (ball.y - robot.y);
        const surfaceVy = robot.vy + spin * (ball.x - robot.x);
        const closing = (ball.vx - surfaceVx) * nx + (ball.vy - surfaceVy) * ny;
        if (closing < 0) {
            ball.vx -= closing * nx;
            ball.vy -= closing * ny;
        }
        const isOnTheirHalf = this.alliance === 'RED' ? ball.x > CENTER : ball.x < CENTER;
        if (isOnTheirHalf && !ball.touchedOnTheirHalf) {
            ball.touchedOnTheirHalf = true;
            this.theirBallsTouched++;
        }
        return false;
    }
}

const direction = (from, to) => toDegrees(Math.atan2(to[1] - from[1], to[0] - from[0]));

function bounceBalls(a, b) {
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const distance = Math.hypot(dx, dy);
    if (distance >= 2 * BALL_RADIUS || distance === 0) {
        return;
    }
    const nx = dx / distance;
    const ny = dy / distance;
    const overlap = 2 * BALL_RADIUS - distance;
    a.x -= nx * overlap / 2;
    a.y -= ny * overlap / 2;
    b.x += nx * overlap / 2;
    b.y += ny * overlap / 2;
    const closing = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny;
    if (closing < 0) {
        const push = -(1 + BALL_BOUNCE) * closing / 2;
        a.vx -= push * nx;
        a.vy -= push * ny;
        b.vx += push * nx;
        b.vy += push * ny;
    }
}
