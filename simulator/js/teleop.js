/**
 * A copy of the ball-assist parts of teleop/CompTeleOpBase.java: the right bumper turns the robot
 * toward the ball in front, the right trigger drives to it with the intake on.
 */
import {rawPose} from './config.js';
import {BallAssist} from './logic.js';
import {stopwatch} from './commands.js';

export class TeleopAssist {
    /** @param robot {follower, drivetrain, storage} as the Java sees them */
    constructor(robot, vision, cfg, clock) {
        Object.assign(this, robot);
        this.ballVision = vision;
        this.cfg = cfg;
        this.assistBallId = -1;
        this.pickupGoal = null;
        this.sincePickupPath = stopwatch(clock);
        this.intakeWanted = false;
        this.triggerWanted = false;
        this.doing = 'driver in control';
    }

    /** @param gamepad {axial, lateral, yaw, rightBumper, rightTrigger, leftTrigger, fire} */
    loop(gamepad) {
        const {axial, lateral} = gamepad;
        const driverYaw = gamepad.yaw;
        this.updateBallVision(gamepad);
        const pickingUp = this.driveToBall(gamepad, axial !== 0 || lateral !== 0 || driverYaw !== 0);
        const yaw = pickingUp ? 0 : this.assistYaw(gamepad, driverYaw);
        this.drivetrain.drive(axial, lateral, yaw);
        this.intakeWanted = gamepad.leftTrigger || gamepad.fire || pickingUp;
        this.triggerWanted = gamepad.fire;
        this.doing = pickingUp ? 'driving itself to a ball' : yaw !== driverYaw ? 'turning toward a ball' : 'driver in control';
    }

    updateBallVision(gamepad) {
        if (gamepad.rightBumper || gamepad.rightTrigger) {
            this.ballVision.look();
        } else {
            this.ballVision.pause();
            this.assistBallId = -1;
        }
        const pose = this.follower.pose();
        this.ballVision.update(pose.x, pose.y, this.drivetrain.getRobotHeading(),
            this.drivetrain.getRobotAngularVelocity(), this.storage.getAmt(), null);
    }

    ballInFront() {
        const pose = this.follower.pose();
        const ball = BallAssist.choose(this.ballVision.balls(), pose.x, pose.y, this.drivetrain.getRobotHeading(),
            this.assistBallId, this.cfg.ASSIST_WIDEST_BEARING);
        if (ball !== null && ball.id !== this.assistBallId) {
            this.assistBallId = ball.id;
            this.ballVision.note('assist', ball.x, ball.y, '');
        }
        return ball;
    }

    assistYaw(gamepad, driverYaw) {
        const ball = gamepad.rightBumper && driverYaw === 0 ? this.ballInFront() : null;
        if (ball === null) {
            return driverYaw;
        }
        const pose = this.follower.pose();
        return BallAssist.turnPower(BallAssist.bearing(ball, pose.x, pose.y, this.drivetrain.getRobotHeading()),
            this.cfg.ASSIST_POWER_PER_DEGREE, this.cfg.ASSIST_MAX_POWER);
    }

    driveToBall(gamepad, sticksMoved) {
        const wanted = gamepad.rightTrigger && !sticksMoved && this.storage.getAmt() < this.cfg.CAPACITY;
        const ball = wanted ? this.ballInFront() : null;
        if (ball === null) {
            if (this.pickupGoal !== null) {
                this.follower.stop();
                this.pickupGoal = null;
            }
            return false;
        }
        const moved = this.pickupGoal === null || this.pickupGoal.id !== ball.id
            || Math.hypot(ball.x - this.pickupGoal.x, ball.y - this.pickupGoal.y) > this.cfg.RETARGET_DISTANCE;
        if (moved && this.sincePickupPath.seconds() > this.cfg.RETARGET_SECONDS) {
            this.sincePickupPath.reset();
            const pose = this.follower.pose();
            const spot = BallAssist.intakeSpot(ball, pose.x, pose.y, this.cfg.INTAKE_REACH);
            const goal = rawPose(spot[0], spot[1], spot[2]);
            const path = this.drivetrain.bassToPath(pose, goal);
            if (path !== null) {
                this.follower.follow(path.linear(pose, goal));
                this.pickupGoal = ball;
                this.ballVision.note('drive to ball', ball.x, ball.y, '');
            }
        }
        return this.pickupGoal !== null;
    }
}
