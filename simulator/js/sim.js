/** One simulated run: the pretend world, the pretend camera, and the copied robot code driving it. */
import {VisionAuto} from './auto.js';
import {command, stopwatch} from './commands.js';
import {AUTO_SECONDS, BALL_RADIUS, CENTER, FIELD, codeConfig, randomSource, worldSettings} from './config.js';
import {BallLocator, toDegrees, toRadians} from './logic.js';
import {GridPlanner, fieldObstacles, pathLength} from './planner.js';
import {TeleopAssist} from './teleop.js';
import {BallVision, SimCamera} from './vision.js';
import {World} from './world.js';

export const STEP_SECONDS = 0.01;
const STEPS_PER_LOOP = 2; // the robot's code runs 50 times a second
const PARKED_WITHIN = 4;
const CALIBRATION_PICTURES = 15;

/** Ball layouts, written for RED and turned round for BLUE. Each returns [x, y, vx, vy, isStuck] rows. */
export const SCENARIOS = {
    scattered: {
        name: 'Scattered balls',
        about: 'Nine balls at random spots on your half and three on theirs. Different every seed.',
        balls: random => [
            ...spread(random, 9, [8, 62], [32, 132]),
            ...spread(random, 3, [80, 132], [20, 120]),
        ],
    },
    group: {
        name: 'A group and some traps',
        about: 'A cluster of three, two singles, one ball that is jammed, one on their half, one under the hive.',
        balls: () => [[36, 30, 0, 0, true], [28, 76], [31, 80], [25, 81], [22, 60], [28, 36], [75, 60], [56, 71]],
    },
    hive: {
        name: 'Balls beside the hive',
        about: 'Six balls close to your hive wall, inside the margin the path planner keeps clear.',
        balls: random => spread(random, 6, [35, 44], [42, 100]),
    },
    rolling: {
        name: 'Rolling balls',
        about: 'Six balls still rolling when auto starts.',
        balls: random => spread(random, 6, [10, 60], [34, 120]).map(([x, y]) => {
            const angle = random.between(0, 2 * Math.PI);
            const speed = random.between(15, 35);
            return [x, y, speed * Math.cos(angle), speed * Math.sin(angle)];
        }),
    },
    empty: {
        name: 'Nothing on the floor',
        about: 'No loose balls, so the robot should fall back to the garden.',
        balls: () => [],
    },
    custom: {
        name: 'Place them yourself',
        about: 'Starts empty. Click the field to add a ball, click a ball to remove it.',
        balls: () => [],
    },
};

function spread(random, count, xRange, yRange) {
    const balls = [];
    for (let tries = 0; balls.length < count && tries < 500; tries++) {
        const spot = [random.between(...xRange), random.between(...yRange)];
        const isInWall = spot[0] > 44 && spot[0] < 50.6 && spot[1] > 48 && spot[1] < 93.4;
        if (!isInWall && balls.every(other => Math.hypot(other[0] - spot[0], other[1] - spot[1]) > 5)) {
            balls.push(spot);
        }
    }
    return balls;
}

export class Sim {
    constructor({mode = 'auto', alliance = 'RED', scenario = 'scattered', seed = 1, settings = worldSettings(),
                 cfg = codeConfig(), extraBalls = [], keepSightings = false} = {}) {
        this.mode = mode;
        this.alliance = alliance;
        this.cfg = cfg;
        this.settings = settings;
        this.keepSightings = keepSightings;
        this.time = 0;
        this.ticks = 0;
        this.isOver = false;
        this.finishedAt = null;
        this.events = [];
        this.counts = {};
        this.overLineSeconds = 0;
        this.gamepad = {axial: 0, lateral: 0, yaw: 0, rightBumper: false, rightTrigger: false, leftTrigger: false, fire: false};
        const random = randomSource(seed);
        this.obstacles = fieldObstacles(alliance, settings.plannerMargin);
        this.planner = new GridPlanner(this.obstacles);
        this.world = new World(settings, random, this.obstacles, alliance, cfg.CAPACITY);
        this.camera = new SimCamera(this.world, settings, random);
        const clock = () => this.time;
        this.vision = new BallVision(this.camera, cfg, clock, (event, x, y, detail) => this.log(event, x, y, detail));
        const robot = {follower: this.world.follower, drivetrain: this.drivetrain(clock), storage: {getAmt: () => this.world.holding}};
        this.auto = new VisionAuto(robot, this.vision, cfg, alliance, clock);
        this.teleop = new TeleopAssist(robot, this.vision, cfg, clock);
        this.brain = mode === 'auto' ? this.auto : this.teleop;
        this.world.place(this.auto.start);
        const garden = this.auto.getGarden;
        this.world.garden.spot = BallLocator.toField([cfg.INTAKE_REACH, 0], garden.x, garden.y, toDegrees(garden.heading));
        this.world.garden.left = settings.gardenBalls;
        for (const at of [this.auto.getParkFlowerPt, this.auto.getGardenFlowerPt]) {
            const spot = BallLocator.toField([cfg.INTAKE_REACH, 0], at.x, at.y, toDegrees(at.heading));
            this.world.flowers.push({name: 'flower', at, spot, left: settings.flowerBalls, emptySince: 0});
        }
        const turn = alliance === 'BLUE' ? ([x, y, vx = 0, vy = 0, stuck]) => [FIELD - x, FIELD - y, -vx, -vy, stuck] : row => row;
        for (const row of [...SCENARIOS[scenario].balls(randomSource(seed * 7919 + 1)).map(turn), ...extraBalls]) {
            this.world.addBall(...row);
        }
        if (mode === 'auto') {
            this.world.holding = cfg.CAPACITY; // the preload
            this.world.mostHeld = cfg.CAPACITY;
            this.auto.startAuto();
        }
    }

    /** What the robot's code calls on Drivetrain.java. */
    drivetrain(clock) {
        const world = this.world;
        const route = (start, end) => this.planner.findPath([start.x, start.y], [end.x, end.y]);
        return {
            getRobotHeading: () => world.robot.heading,
            getRobotAngularVelocity: () => toRadians(world.robot.turnRate),
            pathLength: (start, end) => pathLength(route(start, end)),
            bassToPath: (start, end) => {
                const points = route(start, end);
                if (points.length < 2) {
                    return null;
                }
                const length = pathLength(points);
                return {points, linear: (from, to) => ({points, length, startHeading: toDegrees(from.heading), endHeading: toDegrees(to.heading)})};
            },
            followPath: (path, timeLimit) => {
                const driveTimer = stopwatch(clock);
                return command({
                    start: () => { world.follower.follow(path); driveTimer.reset(); },
                    done: () => !world.follower.isBusy() || driveTimer.seconds() > timeLimit,
                    end: () => world.follower.stop(),
                });
            },
            // ManualDrive.driveOrHold: letting go of the sticks doesn't cancel a path being followed
            drive: (axial, lateral, yaw) => {
                if (axial !== 0 || lateral !== 0 || yaw !== 0 || world.mode === 'manual') {
                    world.driveManually(axial, -lateral, -yaw);
                }
            },
        };
    }

    log(event, x, y, detail = '') {
        this.counts[event] = (this.counts[event] ?? 0) + 1;
        if (event !== 'seen' || this.keepSightings) {
            this.events.push({time: this.time, event, x, y, detail});
        }
    }

    step() {
        this.ticks++;
        this.time = this.ticks * STEP_SECONDS;
        if (!this.isOver && this.ticks % STEPS_PER_LOOP === 0) {
            this.brain.loop(this.gamepad);
            this.world.intakeOn = Boolean(this.brain.intakeWanted);
            this.world.triggerOn = Boolean(this.brain.triggerWanted);
            if (this.mode === 'auto' && (this.auto.isFinished || this.time >= AUTO_SECONDS)) {
                this.finish();
            }
        }
        this.camera.tick(this.time);
        const touchedBefore = this.world.theirBallsTouched;
        this.world.step(STEP_SECONDS);
        this.watchRules(touchedBefore);
    }

    finish() {
        this.isOver = true;
        this.finishedAt = this.time;
        this.world.follower.stop();
        this.world.intakeOn = false;
        this.world.triggerOn = false;
        this.vision.pause();
        const {x, y} = this.world.robot;
        this.log(this.auto.isFinished ? 'finished' : 'ran out of time', x, y, `doing: ${this.auto.doing}`);
    }

    watchRules(touchedBefore) {
        if (this.isOver) {
            return;
        }
        const {x, y} = this.world.robot;
        const isOver = this.world.corners().some(corner => (this.alliance === 'RED' ? corner[0] > CENTER : corner[0] < CENTER));
        if (isOver) {
            if (this.overLineSeconds === 0) {
                this.log('over the centre line', x, y, 'part of the robot is on their half');
            }
            this.overLineSeconds += STEP_SECONDS;
        }
        if (this.world.theirBallsTouched > touchedBefore) {
            this.log('touched their ball', x, y, 'a ball on their half (G402 in auto)');
        }
    }

    /** What the Ball Vision Test's X button does: works out the camera's tilt from a ball 30 in ahead. */
    calibrate() {
        const {robot} = this.world;
        const cfg = this.cfg;
        const spot = BallLocator.toField([cfg.CALIBRATION_BALL_FORWARD, cfg.CALIBRATION_BALL_LEFT], robot.x, robot.y, robot.heading);
        const kept = this.world.balls;
        this.world.balls = [{x: spot[0], y: spot[1], vx: 0, vy: 0}];
        const sightings = [];
        for (let i = 0; i < CALIBRATION_PICTURES; i++) {
            const best = this.camera.takePicture().filter(seen => !seen.isFalse)[0];
            if (best) {
                sightings.push(best);
            }
        }
        this.world.balls = kept;
        if (sightings.length === 0) {
            return null;
        }
        const mean = key => sightings.reduce((sum, seen) => sum + seen[key], 0) / sightings.length;
        const aim = BallLocator.solveAim(mean('right'), mean('up'), cfg.CAMERA_HEIGHT, cfg.CAMERA_FORWARD, cfg.CAMERA_LEFT,
            cfg.CALIBRATION_BALL_FORWARD, cfg.CALIBRATION_BALL_LEFT, BALL_RADIUS);
        return aim === null ? null : {pitch: aim[0], yaw: aim[1], pictures: sightings.length};
    }

    result() {
        const park = this.auto.parkBottom;
        const {robot, balls} = this.world;
        const isOurs = ball => (this.alliance === 'RED' ? ball.x < CENTER : ball.x > CENTER);
        return {
            scored: this.world.scored,
            shots: this.world.shots,
            holding: this.world.holding,
            pickups: this.world.pickups,
            mostHeld: this.world.mostHeld,
            finishedAt: this.finishedAt,
            isParked: this.isOver && Math.hypot(robot.x - park.x, robot.y - park.y) < PARKED_WITHIN,
            overLineSeconds: this.overLineSeconds,
            theirBallsTouched: this.world.theirBallsTouched,
            leftOnOurHalf: balls.filter(isOurs).length,
            bumps: this.world.bumps,
            counts: {...this.counts},
        };
    }
}

/** Plays one whole auto as fast as the computer can. */
export function playAuto(options) {
    const sim = new Sim({...options, mode: 'auto'});
    while (!sim.isOver && sim.time < AUTO_SECONDS + 1) {
        sim.step();
    }
    return sim;
}
