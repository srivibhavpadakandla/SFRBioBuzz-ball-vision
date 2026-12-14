/**
 * SimCamera is the pretend webcam and ball-finding model. BallVision below it is a copy of
 * TeamCode/.../robot/BallVision.java, the code that turns detections into remembered balls.
 */
import {BALL_RADIUS, LENSES, isOurs} from './config.js';
import {BallLocator, BallMap, PoseHistory} from './logic.js';

const VIEW_USED = 0.85;        // BallDetector.VIEW_USED
const STALE_SECONDS = 1.0;     // BallVision.STALE_SECONDS
const SURELY_SEEN_RANGE = 0.7; // BallVision.SURELY_SEEN_RANGE
const INTAKE_RADIUS = 10;      // BallVision.INTAKE_RADIUS
const SMALLEST_FOUND = 6;      // a ball narrower than this many pixels is never found
const ALWAYS_FOUND = 14;

export class SimCamera {
    /** @param world supplies the true robot and balls */
    constructor(world, settings, random) {
        this.world = world;
        this.settings = settings;
        this.random = random;
        this.lens = LENSES[settings.lens];
        this.viewRight = this.lens.width / 2 / this.lens.focal;
        this.viewUp = this.lens.height / 2 / this.lens.focal;
        // Where the camera really is, which can differ from what was typed into the code
        this.real = new BallLocator(settings.cameraHeight, settings.cameraTilt, settings.cameraForward,
            settings.cameraLeft, settings.cameraYaw);
        this.isEnabled = false;
        this.inProgress = null;
        this.readyAt = 0;
        this.newest = null;
    }

    isWorking(now) {
        return !(this.settings.cameraDiesAt > 0 && now >= this.settings.cameraDiesAt);
    }

    latest() {
        return this.newest;
    }

    canSee(view) {
        return view !== null && Math.abs(view[0]) < VIEW_USED * this.viewRight && Math.abs(view[1]) < VIEW_USED * this.viewUp;
    }

    /** Takes a picture, then hands over the result once the model would have finished with it. */
    tick(now) {
        if (!this.isEnabled || !this.isWorking(now)) {
            this.inProgress = null;
            return;
        }
        if (this.inProgress === null) {
            const processingMs = Math.max(10, this.settings.modelMs * (1 + 0.1 * this.random.bell()));
            this.inProgress = {detections: this.takePicture(), takenAt: Math.round(now * 1e9), processingMs};
            this.readyAt = now + processingMs / 1000;
        } else if (now >= this.readyAt) {
            this.newest = this.inProgress;
            this.inProgress = null;
        }
    }

    /** How far along the lens's axis a point at this height is. */
    depthOf(fromRobot, height) {
        const real = this.real;
        const forward = fromRobot[0] - real.cameraForward;
        const left = fromRobot[1] - real.cameraLeft;
        const ahead = forward * Math.cos(real.yaw) + left * Math.sin(real.yaw);
        return ahead * Math.cos(real.pitch) + (height - real.cameraHeight) * Math.sin(real.pitch);
    }

    takePicture() {
        const {robot, balls, solids} = this.world;
        const pixel = 1 / this.lens.focal;
        const blur = Math.max(0.2, Math.min(1, 1 - Math.abs(robot.turnRate) / 250));
        const lensSpot = BallLocator.toField([this.real.cameraForward, this.real.cameraLeft], robot.x, robot.y, robot.heading);
        const detections = [];
        for (const ball of balls) {
            const fromRobot = BallLocator.fromField(ball.x, ball.y, robot.x, robot.y, robot.heading);
            const view = this.real.toView(fromRobot, BALL_RADIUS);
            if (view === null || Math.abs(view[0]) > this.viewRight || Math.abs(view[1]) > this.viewUp
                    || solids.some(solid => crosses(lensSpot, [ball.x, ball.y], solid))) {
                continue;
            }
            const size = 2 * BALL_RADIUS / this.depthOf(fromRobot, BALL_RADIUS);
            const isCutOff = Math.abs(view[0]) + size / 2 > this.viewRight || Math.abs(view[1]) + size / 2 > this.viewUp;
            const bigEnough = Math.max(0, Math.min(1, (size / pixel - SMALLEST_FOUND) / (ALWAYS_FOUND - SMALLEST_FOUND)));
            const chance = this.settings.ballsFound / 100 * bigEnough * blur * (isCutOff ? 0.5 : 1);
            if (this.random() >= chance) {
                continue;
            }
            detections.push({
                label: 'Pollen',
                confidence: Math.max(0.46, Math.min(0.99, 0.78 + 0.08 * this.random.bell())),
                right: view[0] + this.settings.jitterPixels * pixel * this.random.bell(),
                up: view[1] + this.settings.jitterPixels * pixel * this.random.bell(),
                size: size * (1 + 0.05 * this.random.bell()),
            });
        }
        if (this.random() * 100 < this.settings.falsePer100) {
            detections.push({ // something yellow that isn't a ball
                label: 'Pollen',
                confidence: this.random.between(0.46, 0.7),
                right: this.random.between(-this.viewRight, this.viewRight),
                up: this.random.between(-this.viewUp, this.viewUp),
                size: this.random.between(0.02, 0.15),
                isFalse: true,
            });
        }
        return detections;
    }
}

/** True if the straight line between two points passes through the rectangle. */
function crosses(from, to, rect) {
    let enter = 0;
    let leave = 1;
    for (const [start, delta, low, high] of [
        [from[0], to[0] - from[0], rect.x, rect.x + rect.w],
        [from[1], to[1] - from[1], rect.y, rect.y + rect.h],
    ]) {
        if (delta === 0) {
            if (start < low || start > high) {
                return false;
            }
            continue;
        }
        const a = (low - start) / delta;
        const b = (high - start) / delta;
        enter = Math.max(enter, Math.min(a, b));
        leave = Math.min(leave, Math.max(a, b));
    }
    return enter < leave;
}

/** BallVision.java */
export class BallVision {
    /** @param clock seconds; log gets (event, x, y, detail) */
    constructor(camera, cfg, clock, log) {
        this.camera = camera;
        this.cfg = cfg;
        this.clock = clock;
        this.log = log;
        this.poses = new PoseHistory(2);
        this.isLooking = false;
        this.startedAt = 0;
        this.lastFrame = 0;
        this.lastStorageCount = Number.MAX_SAFE_INTEGER; // nothing counts as a pickup until the first update
        this.judged = []; // for the camera picture: what became of each detection in the newest picture
        this.forgetBalls();
    }

    nanoTime() {
        return Math.round(this.clock() * 1e9);
    }

    look() {
        if (this.isLooking) {
            return;
        }
        this.isLooking = true;
        this.startedAt = this.nanoTime();
        this.camera.isEnabled = true;
    }

    pause() {
        if (this.isLooking) {
            this.isLooking = false;
            this.camera.isEnabled = false;
        }
    }

    forgetBalls() {
        const cfg = this.cfg;
        this.map = new BallMap(cfg.SAME_BALL_RADIUS, cfg.PICTURES_TO_CONFIRM, cfg.PICTURES_TO_DROP, cfg.REMEMBER_SECONDS);
        this.locator = new BallLocator(cfg.CAMERA_HEIGHT, cfg.CAMERA_PITCH_UP, cfg.CAMERA_FORWARD, cfg.CAMERA_LEFT,
            cfg.CAMERA_YAW_LEFT);
    }

    update(x, y, headingDegrees, turnRate, storageCount, onlySide) {
        const now = this.nanoTime();
        this.poses.add(now, x, y, headingDegrees);
        this.notePickups(x, y, headingDegrees, storageCount);
        const frame = this.isLooking ? this.camera.latest() : null;
        if (frame === null || frame.takenAt === this.lastFrame || frame.takenAt < this.startedAt
                || Math.abs(turnRate) > this.cfg.MAX_TURN_RATE || this.getProblem() !== null) {
            return;
        }
        this.lastFrame = frame.takenAt;
        const pose = this.poses.at(frame.takenAt);
        if (pose !== null) {
            this.addSightings(frame, pose, onlySide);
        }
    }

    secondsPerLook() {
        const frame = this.camera.latest();
        const needed = frame === null ? 0 : (this.cfg.PICTURES_TO_CONFIRM + 2) * frame.processingMs / 1000;
        return Math.min(this.cfg.MAX_LOOK_SECONDS, Math.max(this.cfg.LOOK_SECONDS, needed));
    }

    addSightings(frame, pose, onlySide) {
        const seen = [];
        let detail = `${frame.processingMs.toFixed(0)} ms`;
        this.judged = [];
        for (const ball of frame.detections) {
            const verdict = this.judge(ball, pose, onlySide);
            this.judged.push({ball, verdict: verdict.reason});
            if (verdict.spot) {
                seen.push(verdict.spot);
                detail += `; ${verdict.spot[0].toFixed(1)} ${verdict.spot[1].toFixed(1)} (${ball.confidence.toFixed(2)})`;
            }
        }
        this.map.update(seen, frame.takenAt / 1e9, (ballX, ballY) => this.shouldSee(ballX, ballY, pose));
        this.log('seen', pose[0], pose[1], detail);
    }

    /** The checks from addSightings, one at a time so the picture can say why a detection was dropped. */
    judge(ball, pose, onlySide) {
        if (!this.isPollen(ball)) {
            return {reason: 'not sure enough'};
        }
        if (!this.sizeAgrees(ball)) {
            return {reason: 'wrong size'};
        }
        const fromRobot = this.locate(ball);
        if (fromRobot === null) {
            return {reason: 'above the floor'};
        }
        if (Math.hypot(fromRobot[0], fromRobot[1]) > this.cfg.MAX_RANGE) {
            return {reason: 'too far'};
        }
        const spot = BallLocator.toField(fromRobot, pose[0], pose[1], pose[2]);
        if (onlySide !== null && !isOurs(this.cfg, spot[0], spot[1], onlySide)) {
            return {reason: 'not on our side'};
        }
        return {reason: 'used', spot};
    }

    isPollen(seen) {
        return seen.label.toLowerCase() === 'pollen' && seen.confidence >= this.cfg.MIN_CONFIDENCE;
    }

    locate(seen) {
        return this.locator.toRobot(seen.right, seen.up, BALL_RADIUS);
    }

    sizeAgreement(seen) {
        return BallLocator.sizeDepth(seen.size, BALL_RADIUS) / this.locator.floorDepth(seen.right, seen.up, BALL_RADIUS);
    }

    sizeAgrees(seen) {
        const most = this.cfg.SIZE_CHECK;
        const ratio = this.sizeAgreement(seen);
        return most <= 1 || (ratio > 1 / most && ratio < most);
    }

    bestPollen() {
        const frame = this.camera.latest();
        let best = null;
        for (const seen of frame === null ? [] : frame.detections) {
            if (this.isPollen(seen) && (best === null || seen.confidence > best.confidence)) {
                best = seen;
            }
        }
        return best;
    }

    shouldSee(ballX, ballY, pose) {
        const fromRobot = BallLocator.fromField(ballX, ballY, pose[0], pose[1], pose[2]);
        return Math.hypot(fromRobot[0], fromRobot[1]) < SURELY_SEEN_RANGE * this.cfg.MAX_RANGE
            && this.camera.canSee(this.locator.toView(fromRobot, BALL_RADIUS));
    }

    notePickups(x, y, headingDegrees, storageCount) {
        for (let i = this.lastStorageCount; i < storageCount; i++) {
            const intake = BallLocator.toField([this.cfg.INTAKE_REACH, 0], x, y, headingDegrees);
            this.map.collected(intake[0], intake[1], INTAKE_RADIUS);
            if (this.isLooking) {
                this.log('picked up', intake[0], intake[1], `now holding ${i + 1}`);
            }
        }
        this.lastStorageCount = storageCount;
    }

    balls() {
        return this.getProblem() === null ? this.map.balls() : [];
    }

    find(id) {
        return this.map.get(id);
    }

    skip(ball) {
        this.map.skip(ball);
    }

    getProblem() {
        if (!this.camera.isWorking(this.clock())) {
            return 'camera ERROR';
        }
        const frame = this.camera.latest();
        const newest = frame === null ? this.startedAt : Math.max(this.startedAt, frame.takenAt);
        return this.isLooking && this.nanoTime() - newest > STALE_SECONDS * 1e9 ? 'no new pictures from the camera' : null;
    }

    getStatus() {
        return this.getProblem() ?? `${this.isLooking ? 'looking' : 'paused'}, balls known: ${this.map.balls().length}`;
    }

    note(event, x, y, detail) {
        this.log(event, x, y, detail);
    }
}
