/**
 * A copy of auto/VisionAutoBase.java, with the few parts of AutoBase.java it uses. sources.js has FixedSources.java. The method
 * names and their order match the Java so the two can be read side by side.
 */
import {command, instant, lazy, loop, sequential, stopwatch, until, waitMs} from './commands.js';
import {AUTO_SECONDS, isOurs, poseFactory, rawPose} from './config.js';
import {AutoBudget, BallAssist, BallRoute, toDegrees} from './logic.js';
import {FixedSources} from './sources.js';

const EXTRA_DRIVE_SECONDS = 1.5;
const SAME_PLACE = 12; // inches
const SHOOT_CYCLE_MS = 4000;

export class VisionAuto {
    /** @param robot {follower, drivetrain, storage} as the Java sees them */
    constructor(robot, vision, cfg, alliance, clock) {
        Object.assign(this, robot);
        this.vision = vision;
        this.cfg = cfg;
        this.alliance = alliance;
        this.clock = clock;
        this.autoTimer = stopwatch(clock);
        this.sinceRetarget = stopwatch(clock);
        this.plannedLegs = new Map();
        this.plannerWorks = true;
        this.slowestPlanMs = 0;
        this.foundNothing = false;
        this.target = null;
        this.emptyLookAt = null;
        this.countBefore = 0;
        this.intakeWanted = false;
        this.triggerWanted = false;
        this.isFinished = false;
        this.doing = 'waiting for start';
        this.initPoses(poseFactory(alliance));
        this.budget = new AutoBudget(AUTO_SECONDS, cfg.SHOOT_SECONDS, cfg.SPARE_SECONDS, cfg.DRIVE_SPEED);
        this.route = new BallRoute(cfg.DRIVE_SPEED, cfg.SECONDS_PER_BALL, cfg.SHOOT_SECONDS);
        this.shootSpot = this.shootGardenSideInside; // where this trip's load gets shot from
        this.sources = new FixedSources(this);
    }

    initPoses(p) {
        this.start = p.of(58.6072, 10.1332, 90);
        this.preGetGarden = p.of(8, 24, 265);
        this.getGarden = p.of(6, 15, 265);
        this.shootGardenSideInside = p.of(56.8354, 28.2155, 90);
        this.shootNotGardenSideOutside = p.of(40.08, 141.5 - 27.28, 300);
        this.preParkFlowerPt = p.of(50.0192, 119.1816, 90);
        this.getParkFlowerPt = p.of(50.0192, 125.8649, 90);
        this.preGardenFlowerPt = p.of(24.8236, 50.8605, 180);
        this.getGardenFlowerPt = p.of(17.6339, 50.6516, 180);
        this.parkBottom = p.of(11.116, 94.5488, 352.95);
        this.ourSide = p.of(35, 70.75, 0);
    }

    startAuto() {
        this.autoTimer.reset();
        this.routine = this.autoRoutine();
        this.routine.start();
    }

    loop() {
        if (!this.isFinished) {
            this.routine.execute();
            if (this.routine.done()) {
                this.routine.end(false);
                this.isFinished = true;
            }
        }
        const pose = this.follower.pose();
        this.vision.update(pose.x, pose.y, this.drivetrain.getRobotHeading(),
            this.drivetrain.getRobotAngularVelocity(), this.storage.getAmt(), this.alliance);
    }

    autoRoutine() {
        return sequential(
            this.driveBackToShoot(),
            this.shootCycle(),
            this.trips(),
            this.say('parking'),
            this.toParkBottom(),
            this.end(),
        );
    }

    trips() {
        return lazy(() => (this.secondsToCollect() < this.cfg.MIN_TRIP_SECONDS || this.mustGoBack()
            ? nothing()
            : sequential(this.collect(), lazy(() => (this.storage.getAmt() > 0
                ? sequential(this.shootWhatWeHave(), this.trips()) : nothing())))));
    }

    /** The garden gives a full load in one stop, so it comes first. Then the flowers, then balls it can see. */
    collect() {
        return lazy(() => (this.sources.gardenComesFirst()
            ? sequential(this.sources.collectFromGarden(), lazy(() => (this.sources.gardenIsDry && !this.isFull()
                && !this.mustGoBack() ? this.collectElsewhere() : nothing())))
            : this.collectElsewhere()));
    }

    collectElsewhere() {
        return lazy(() => {
            const flower = this.sources.nextFlower();
            return flower !== null ? this.sources.collectFromFlower(flower) : sequential(this.collectSeenBalls(),
                lazy(() => (this.sources.shouldUseGarden() ? this.sources.collectFromGarden() : nothing())));
        });
    }

    shootWhatWeHave() {
        return lazy(() => (this.storage.getAmt() > 0
            ? sequential(this.driveBackToShoot(), this.shootCycle())
            : nothing()));
    }

    driveBackToShoot() {
        return sequential(
            this.run(() => {
                this.doing = 'driving to the shooting spot';
                if (this.cfg.LOOK_WHILE_DRIVING) {
                    this.vision.look();
                }
            }),
            lazy(() => this.driveTo(this.shootSpot, 7)),
            this.run(() => this.vision.pause()),
        );
    }

    collectSeenBalls() {
        return sequential(
            this.run(() => {
                this.shootSpot = this.sources.nearestShootSpot();
                this.foundNothing = false;
                this.intakeWanted = true;
                this.vision.look();
            }),
            until(loop(sequential(this.chooseBall(), this.driveToBall(), this.checkPickup())),
                () => this.foundNothing || this.isFull() || this.mustGoBack()),
            this.run(() => {
                this.intakeWanted = false;
                this.target = null;
                this.vision.pause();
            }),
        );
    }

    chooseBall() {
        const total = stopwatch(this.clock);
        const steady = stopwatch(this.clock);
        let lookedLeft = false;
        let skipLook = false;
        return command({
            start: () => {
                this.doing = 'looking for balls';
                total.reset();
                steady.reset();
                lookedLeft = false;
                this.target = null;
                this.plannedLegs.clear();
                this.vision.look();
                skipLook = !this.planNextBall() && this.lookedHereForNothing();
                if (this.target === null && !skipLook) {
                    this.turnToOurSide(0);
                }
            },
            execute: () => {
                if (skipLook) {
                    return;
                }
                if (Math.abs(this.drivetrain.getRobotAngularVelocity()) > this.cfg.MAX_TURN_RATE) {
                    steady.reset();
                }
                if (!this.planNextBall() && !lookedLeft && this.lookIsOver(steady, total, 1)) {
                    lookedLeft = true;
                    steady.reset();
                    this.turnToOurSide(this.cfg.LOOK_SWEEP_DEGREES);
                }
            },
            done: () => skipLook || this.target !== null || this.vision.getProblem() !== null
                || (lookedLeft && this.lookIsOver(steady, total, 2)),
            end: () => {
                this.foundNothing = this.target === null;
                if (this.foundNothing && !skipLook && this.vision.getProblem() === null) {
                    this.emptyLookAt = this.follower.pose();
                }
            },
        });
    }

    /** True if a look from about here has already come up with nothing to collect. Looking again costs a garden ball or two. */
    lookedHereForNothing() {
        return this.emptyLookAt !== null && distance(this.follower.pose(), this.emptyLookAt) < SAME_PLACE;
    }

    lookIsOver(steady, total, looks) {
        const perLook = this.vision.secondsPerLook();
        return steady.seconds() > perLook || total.seconds() > looks * (perLook + this.cfg.MAX_SETTLE_SECONDS);
    }

    turnToOurSide(extraDegrees) {
        const pose = this.follower.pose();
        this.follower.hold(rawPose(pose.x, pose.y, directionTo(pose, this.ourSide.x, this.ourSide.y) + extraDegrees));
    }

    planNextBall() {
        if (this.target !== null) {
            return true;
        }
        const best = this.bestRoute(this.follower.pose());
        if (best.length === 0) {
            return false;
        }
        this.target = best[0];
        this.vision.note('target', this.target.x, this.target.y, `first of ${best.length}`);
        return true;
    }

    bestRoute(pose) {
        const start = [pose.x, pose.y];
        const home = [this.shootSpot.x, this.shootSpot.y];
        const legs = this.cfg.PLAN_AROUND_OBSTACLES ? this.plannedLegsFrom(pose) : BallRoute.straight(start, home);
        return this.route.best(this.vision.balls(), start, legs, this.storage.getAmt(), this.cfg.CAPACITY,
            this.secondsToCollect());
    }

    plannedLegsFrom(pose) {
        return {
            fromStart: ball => this.planned(pose, ball)[0],
            toHome: ball => this.planned(pose, ball)[1],
        };
    }

    planned(pose, ball) {
        let legs = this.plannedLegs.get(ball.id);
        if (legs === undefined) {
            const stop = this.intakePose(pose, ball);
            legs = [this.drivetrain.pathLength(pose, stop), this.drivetrain.pathLength(stop, this.shootSpot)];
            this.plannedLegs.set(ball.id, legs);
        }
        return legs;
    }

    driveToBall() {
        const timer = stopwatch(this.clock);
        let timeLimit = 0;
        return command({
            start: () => {
                timer.reset();
                this.countBefore = this.storage.getAmt();
                if (this.target === null) {
                    return;
                }
                this.doing = 'driving to a ball';
                if (!this.cfg.LOOK_WHILE_DRIVING) {
                    this.vision.pause();
                }
                const pose = this.follower.pose();
                timeLimit = EXTRA_DRIVE_SECONDS
                    + Math.hypot(this.target.x - pose.x, this.target.y - pose.y) / this.cfg.DRIVE_SPEED;
                this.steerTo(this.target);
            },
            execute: () => this.followTarget(),
            done: () => this.target === null || this.pickedUp() || this.vision.find(this.target.id) === null
                || !this.follower.isBusy() || timer.seconds() > timeLimit,
            end: () => this.follower.stop(),
        });
    }

    followTarget() {
        const now = this.target === null ? null : this.vision.find(this.target.id);
        if (now === null || this.sinceRetarget.seconds() < this.cfg.RETARGET_SECONDS
                || Math.hypot(now.x - this.target.x, now.y - this.target.y) < this.cfg.RETARGET_DISTANCE) {
            return;
        }
        this.target = now;
        this.vision.note('retarget', now.x, now.y, '');
        this.steerTo(now);
    }

    steerTo(ball) {
        this.sinceRetarget.reset();
        const pose = this.follower.pose();
        const goal = this.intakePose(pose, ball);
        const path = this.drivetrain.bassToPath(pose, goal);
        if (path === null) {
            this.vision.note('no path', ball.x, ball.y, 'skipping it');
            this.vision.skip(ball);
            this.target = null;
            this.follower.stop();
            return;
        }
        this.follower.follow(path.linear(pose, goal));
    }

    checkPickup() {
        return sequential(
            this.run(() => { this.doing = this.target === null ? this.doing : 'waiting for the ball to come in'; }),
            this.waitForPickup(this.cfg.PICKUP_WAIT_SECONDS),
            lazy(() => (this.stillThere()
                ? sequential(
                    this.run(() => this.vision.note('retry', this.target.x, this.target.y, '')),
                    this.move(this.cfg.RETRY_PUSH),
                    this.waitForPickup(this.cfg.RETRY_SECONDS),
                    lazy(() => (this.stillThere() ? this.giveUp() : nothing())))
                : nothing())),
        );
    }

    waitForPickup(seconds) {
        const timer = stopwatch(this.clock);
        return command({start: () => timer.reset(), done: () => !this.stillThere() || timer.seconds() > seconds});
    }

    move(inches) {
        return this.run(() => {
            const pose = this.follower.pose();
            this.follower.hold(rawPose(pose.x + inches * Math.cos(pose.heading), pose.y + inches * Math.sin(pose.heading),
                toDegrees(pose.heading)));
        });
    }

    giveUp() {
        return sequential(
            this.run(() => {
                this.vision.note('missed', this.target.x, this.target.y, 'skipping it');
                this.vision.skip(this.target);
            }),
            this.move(-this.cfg.BACK_UP),
            lazy(() => until(waitMs((this.cfg.BACK_UP_SECONDS + this.vision.secondsPerLook()) * 1000, this.clock),
                () => this.vision.balls().length > 0)),
        );
    }

    stillThere() {
        return this.target !== null && !this.pickedUp() && this.vision.find(this.target.id) !== null;
    }

    pickedUp() {
        return this.storage.getAmt() > this.countBefore;
    }

    isFull() {
        return this.storage.getAmt() >= this.cfg.CAPACITY;
    }

    secondsToCollect() {
        return this.sources.secondsToCollect(this.shootSpot);
    }

    mustGoBack() {
        return this.budget.mustGoBack(this.autoTimer.seconds(),
            distance(this.follower.pose(), this.shootSpot), distance(this.shootSpot, this.parkBottom));
    }

    note(event, detail) {
        const pose = this.follower.pose();
        this.vision.note(event, pose.x, pose.y, detail);
    }

    /**
     * Straight at the ball if the planner can get the robot there. If not (a ball beside the hive wall
     * is inside the planner's keep-out), from another side, staying on our half.
     */
    intakePose(robotPose, ball) {
        const reach = this.cfg.INTAKE_REACH;
        const straight = BallAssist.intakeSpot(ball, robotPose.x, robotPose.y, reach);
        if (!this.cfg.TRY_OTHER_SIDES || !this.cfg.PLAN_AROUND_OBSTACLES || this.canDriveTo(robotPose, straight)) {
            return rawPose(straight[0], straight[1], straight[2]);
        }
        const spot = BallAssist.otherIntakeSpot(ball, robotPose.x, robotPose.y, reach,
            other => isOurs(this.cfg, other[0], other[1], this.alliance) && this.canDriveTo(robotPose, other)) ?? straight;
        return rawPose(spot[0], spot[1], spot[2]);
    }

    canDriveTo(robotPose, spot) {
        return Number.isFinite(this.drivetrain.pathLength(robotPose, rawPose(spot[0], spot[1], spot[2])));
    }

    // ---- from AutoBase.java ----

    run(action) {
        return instant(action);
    }

    say(doing) {
        return instant(() => { this.doing = doing; });
    }

    toPreGarden() { return this.driveTo(this.preGetGarden, 4); }
    toGarden() { return this.driveTo(this.getGarden, 2.5); }
    toParkBottom() { return this.driveTo(this.parkBottom, 13); }

    driveTo(target, timeLimit) {
        return lazy(() => {
            const pose = this.follower.pose();
            const maybePath = this.drivetrain.bassToPath(pose, target);
            if (maybePath === null) {
                return instant(() => this.follower.hold(pose));
            }
            return this.drivetrain.followPath(maybePath.linear(pose, target), timeLimit);
        });
    }

    shootCycle() {
        const shootTimer = stopwatch(this.clock);
        return command({
            start: () => {
                this.doing = 'shooting';
                shootTimer.reset();
                this.intakeWanted = false;
                this.triggerWanted = false;
            },
            execute: () => {
                this.intakeWanted = true;
                this.triggerWanted = true;
            },
            done: () => shootTimer.seconds() * 1000 >= SHOOT_CYCLE_MS || this.storage.getAmt() <= 0,
            end: () => {
                this.intakeWanted = false;
                this.triggerWanted = false;
            },
        });
    }

    getGardenUntilFull() {
        const timerout = stopwatch(this.clock);
        return sequential(
            this.run(() => timerout.reset()),
            this.toPreGarden(),
            this.run(() => { this.intakeWanted = true; }),
            until(loop(sequential(this.toGarden(), waitMs(500, this.clock), this.toPreGarden())),
                () => this.storage.getAmt() >= 4 || timerout.seconds() > 4),
            this.toPreGarden(),
            this.run(() => { this.intakeWanted = false; }),
        );
    }

    getGardenUntilQuiet(quietSeconds) {
        const quiet = stopwatch(this.clock);
        let count = 0;
        return sequential(
            this.toPreGarden(),
            this.run(() => { this.intakeWanted = true; }),
            this.toGarden(),
            this.run(() => {
                quiet.reset();
                count = this.storage.getAmt();
            }),
            until(loop(sequential(waitMs(500, this.clock), this.toPreGarden(), this.toGarden())), () => {
                if (this.storage.getAmt() !== count) { // a ball came in, so start waiting again
                    count = this.storage.getAmt();
                    quiet.reset();
                }
                return this.storage.getAmt() >= 4 || quiet.seconds() > quietSeconds;
            }),
            this.toPreGarden(),
            this.run(() => { this.intakeWanted = false; }),
        );
    }

    getParkFlowerUntilFull() { return this.getFlowerUntilFull(this.preParkFlowerPt, this.getParkFlowerPt, 4); }
    getGardenFlowerUntilFull() { return this.getFlowerUntilFull(this.preGardenFlowerPt, this.getGardenFlowerPt, 5); }

    /** Both of the Java's flower routines. The simulator has no ramp to lower. */
    getFlowerUntilFull(pre, flower, preSeconds) {
        const timerout = stopwatch(this.clock);
        const toPre = () => this.driveTo(pre, preSeconds);
        return sequential(
            this.run(() => timerout.reset()),
            toPre(),
            until(loop(sequential(this.driveTo(flower, 1.5), this.run(() => { this.intakeWanted = true; }),
                waitMs(1000, this.clock), toPre())), () => this.storage.getAmt() >= 4 || timerout.seconds() > 4),
            toPre(),
            this.run(() => { this.intakeWanted = false; }),
        );
    }

    end() {
        return instant(() => { this.doing = 'finished'; });
    }
}

const nothing = () => instant(() => {});
const distance = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
const directionTo = (from, x, y) => toDegrees(Math.atan2(y - from.y, x - from.x));
