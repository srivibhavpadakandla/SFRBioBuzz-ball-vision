/** Numbers the simulator starts from: the code's settings, the robot's measurements, and the pretend world. */
import {toRadians} from './logic.js';

export const FIELD = 141.5; // inches, as in BallVisionConfig.FIELD_SIZE
export const CENTER = FIELD / 2;
export const BALL_RADIUS = 1.4;
export const AUTO_SECONDS = 30;

/** BallVisionConfig.java. The camera position is NaN on the robot until someone measures it. */
export function codeConfig() {
    return {
        MIN_CONFIDENCE: 0.45,
        CAMERA_HEIGHT: 7, CAMERA_FORWARD: 10, CAMERA_LEFT: 0, CAMERA_PITCH_UP: -20, CAMERA_YAW_LEFT: 0,
        CALIBRATION_BALL_FORWARD: 30, CALIBRATION_BALL_LEFT: 0,
        LOOK_SECONDS: 0.6, MAX_LOOK_SECONDS: 1.5, MAX_SETTLE_SECONDS: 0.8, LOOK_SWEEP_DEGREES: 35, MAX_TURN_RATE: 1.5, MAX_RANGE: 72,
        SIZE_CHECK: 1.8, LOOK_WHILE_DRIVING: true,
        SAME_BALL_RADIUS: 5, PICTURES_TO_CONFIRM: 3, PICTURES_TO_DROP: 4, REMEMBER_SECONDS: 12,
        CENTER_LINE_MARGIN: 12, WALL_MARGIN: 2,
        CAPACITY: 4, INTAKE_REACH: 7.6, RETARGET_DISTANCE: 2, RETARGET_SECONDS: 0.3, PICKUP_WAIT_SECONDS: 0.5,
        RETRY_PUSH: 4, RETRY_SECONDS: 1.0, BACK_UP: 12, BACK_UP_SECONDS: 0.4,
        DRIVE_SPEED: 30, SECONDS_PER_BALL: 0.7, SHOOT_SECONDS: 4, SPARE_SECONDS: 2, MIN_TRIP_SECONDS: 3, TOP_UP_ON_LAST_TRIP: true, GARDEN_FIRST: true, GARDEN_DRY_SECONDS: 1, TRY_OTHER_SIDES: false,
        USE_FLOWERS: true, FLOWER_SECONDS: 3, SOURCE_BALLS: 4,
        PLAN_AROUND_OBSTACLES: true,
        ASSIST_POWER_PER_DEGREE: 0.015, ASSIST_MAX_POWER: 0.4, ASSIST_WIDEST_BEARING: 50,
    };
}

/** BallVisionConfig.isOurs */
export function isOurs(cfg, x, y, alliance) {
    const onField = x > cfg.WALL_MARGIN && x < FIELD - cfg.WALL_MARGIN
        && y > cfg.WALL_MARGIN && y < FIELD - cfg.WALL_MARGIN;
    const ourSide = alliance === 'RED' ? x < CENTER - cfg.CENTER_LINE_MARGIN : x > CENTER + cfg.CENTER_LINE_MARGIN;
    return onField && ourSide;
}

/** Measured from the CAD (Main.gltf): inches from the robot's centre, forward is toward the intake. */
export const ROBOT = {
    front: 11.27, rear: -7.13, left: 8.3, right: -8.09,
    intakeReach: 7.6,   // roller axle
    intakeHalfWidth: 5, // gap between the intake's side plates
    rollerReach: 2.5,   // how far past the roller axle a ball's centre is when the roller first touches it
    image: {file: 'robot_top.png', pixelsPerInch: 28, centerX: 346.6, centerY: 332.4, width: 590, height: 548},
};

/** Lens calibration the FTC SDK ships for these webcams at 640x480. */
export const LENSES = {
    C270: {name: 'Logitech C270', focal: 822.317, width: 640, height: 480},
    C920: {name: 'Logitech C920', focal: 622.001, width: 640, height: 480},
};

/** The pretend world. Drive speeds are the team's tuned Pedro constants; the rest are guesses to change. */
export function worldSettings() {
    return {
        forwardSpeed: 69.9, strafeSpeed: 52.4, acceleration: 70, turnSpeed: 300,
        pickupChance: 100, shotSeconds: 0.7, shotAccuracy: 100,
        // Where the camera really is. The code's idea of it is CAMERA_* in codeConfig().
        lens: 'C270', cameraHeight: 7, cameraForward: 10, cameraLeft: 0, cameraTilt: -20, cameraYaw: 0,
        modelMs: 120, ballsFound: 90, jitterPixels: 2, falsePer100: 2, cameraDiesAt: 0,
        drift: 0, plannerMargin: 12, fieldCentric: false,
        gardenBalls: 4, flowerBalls: 4, // the manual stages 4 POLLEN in each GARDEN and each FLOWER
    };
}

/** Like the team's PoseFactory: RED as written, BLUE turned half way round the middle of the field. */
export function poseFactory(alliance) {
    return {
        of: (x, y, degrees) => (alliance === 'BLUE'
            ? {x: FIELD - x, y: FIELD - y, heading: toRadians(degrees + 180)}
            : {x, y, heading: toRadians(degrees)}),
    };
}

export const rawPose = (x, y, degrees) => ({x, y, heading: toRadians(degrees)});

/** A small seeded random source, so every run can be repeated. */
export function randomSource(seed) {
    let state = seed >>> 0;
    const next = () => {
        state = (state + 0x6D2B79F5) >>> 0;
        let t = state;
        t = Math.imul(t ^ (t >>> 15), t | 1);
        t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    next.bell = () => Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next());
    next.between = (low, high) => low + (high - low) * next();
    return next;
}
