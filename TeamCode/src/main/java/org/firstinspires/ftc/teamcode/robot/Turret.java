package org.firstinspires.ftc.teamcode.robot;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.robot.Robot;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.function.DoubleSupplier;
@Configurable
public class Turret {
    private final CRServo turretServo;
    private final CRServo turretServo2;
    private final DcMotorEx turretEncoder;
    private final TouchSensor hallEffectSensor;


    public static double kP = 0.000054;
    public static double unwindKP = 0.0001;
    public static double kD = 0.000003;
    public static double kF = 0.0735;
    public static double kS = 0.085; //static power to overcome friction
    public static double smoothing = 45;
    private double lastPos = 0.0;
    private double power = 0.0;

    private double localizePow = 0.12;
    private double localizeDx = 50;
    private double zeroOffset = 0;
    private double startTicks;

    private double currPos = 0;
    private double rawPos;
    private double activeTargetTicks = Double.NaN;
    public double continuousTargetHeading = Double.NaN;
    public double targetTurretHeading = Double.NaN;
    private boolean hallEffectWasPressed = false;
    private final ElapsedTime timer = new ElapsedTime();

    public void restartTimer() {
        timer.reset();
    }

    private enum LocalizeState {
        OFFSET,
        NEGATIVE,
        UNDEFINED,
        POSITIVE
    }
    private LocalizeState localizeState = LocalizeState.OFFSET;
    private double goalHeading;
    public enum TurretState {
        LOCALIZING,
        AIMING,
        UNWINDING,
        MANUAL
    }
    private TurretState turretState = TurretState.LOCALIZING;
    public Turret(CRServo turretServo, CRServo turretServo2, DcMotorEx turretEncoder, TouchSensor turretHallEffect) {
        this.turretServo = turretServo;
        this.turretServo2 = turretServo2;
        this.turretEncoder = turretEncoder;
        hallEffectSensor = turretHallEffect;
        startTicks = getEncoderTicks();
    }

    public void updateTurret() {
        double deltaTime = timer.seconds();
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.pollenElementVelocity[1], ShooterConfig.pollenElementVelocity[0]));
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        timer.reset();

        switch (turretState) {
            case LOCALIZING:
                localizeTurret();
                break;
            case AIMING:
                aim(deltaTime);
                break;
            case UNWINDING:
                emergencyUnWind(true, deltaTime); // true doesnt matter here
                break;
            case MANUAL:
                setManualTurret();
        }

        lastPos = currPos;
        hallEffectWasPressed = hallEffectSensor.isPressed();
    }
    public void updateTurretReloc() {
        double deltaTime = timer.seconds();
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.pollenElementVelocity[1], ShooterConfig.pollenElementVelocity[0]));
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        timer.reset();
        if (hallEffectSensor.isPressed()) {
            relocalizeIfLimitHit(true, hallEffectWasPressed);
        }
        switch (turretState) {
            case LOCALIZING:
                localizeTurret();
                break;
            case AIMING:
                aim(deltaTime);
                break;
            case UNWINDING:
                emergencyUnWind(true, deltaTime); // true doesnt matter here
                break;
            case MANUAL:
                setManualTurret();
        }

        lastPos = currPos;
    }

    public void updateTurretVals() {
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.pollenElementVelocity[1], ShooterConfig.pollenElementVelocity[0]));
        int transformedTargetPosition = (int) targetHeadingToTargetPos(goalHeading);
        activeTargetTicks = transformedTargetPosition;
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        timer.reset();
        lastPos = currPos;
    }

    public void localizeTurretOffset() {
        //use the Cow Path Problem algorithm to find the hall effect zero point
        if (!hallEffectSensor.isPressed()) {
            if (localizeDx > RobotConfig.MAX_TURRET_TICKS || -localizeDx < RobotConfig.MIN_TURRET_TICKS) {
                localizeState = LocalizeState.UNDEFINED;
            }
            switch(localizeState) {
                case OFFSET:
                    if (rawPos <= startTicks - RobotConfig.TURRET_TICKS_PER_REV / 2) {
                        localizeState = LocalizeState.NEGATIVE;
                        startTicks = rawPos;
                        break;
                    }
                    setServosPower(-localizePow*3);
                    break;
                case NEGATIVE:
                    if (rawPos <= (startTicks - localizeDx)) {
                        localizeState = LocalizeState.POSITIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(-localizePow);
                    break;
                case POSITIVE:
                    if (rawPos >= (startTicks + localizeDx)) {
                        localizeState = LocalizeState.NEGATIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(localizePow);
                    break;
                case UNDEFINED:
                    zeroOffset = startTicks;
                    turretState = TurretState.AIMING;
                    setServosPower(0.0);
                    break;
            }
        } else {
            setServosPower(0.0);
            zeroOffset = rawPos + RobotConfig.HALL_TO_ZERO_OFFSET_TICKS;
            currPos = rawPos - zeroOffset;
            lastPos = currPos;
            turretState = TurretState.AIMING;
        }
    }
    public void localizeTurret() {
        //use the Cow Path Problem algorithm to find the hall effect zero point
        if (!hallEffectSensor.isPressed()) {
            if (localizeDx > RobotConfig.MAX_TURRET_TICKS || -localizeDx < RobotConfig.MIN_TURRET_TICKS) {
                localizeState = LocalizeState.UNDEFINED;
            }
            switch(localizeState) {
                case OFFSET:
                    localizeState = LocalizeState.NEGATIVE;
                    break;
                case NEGATIVE:
                    if (rawPos <= (startTicks - localizeDx)) {
                        localizeState = LocalizeState.POSITIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(-localizePow);
                    break;
                case POSITIVE:
                    if (rawPos >= (startTicks + localizeDx)) {
                        localizeState = LocalizeState.NEGATIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(localizePow);
                    break;
                case UNDEFINED:
                    zeroOffset = startTicks;
                    turretState = TurretState.AIMING;
                    setServosPower(0.0);
                    break;
            }
        } else {
            setServosPower(0.0);
            zeroOffset = rawPos + RobotConfig.HALL_TO_ZERO_OFFSET_TICKS;
            currPos = rawPos - zeroOffset;
            lastPos = currPos;
            turretState = TurretState.AIMING;
        }
    }

    private void lolcalizeTurret() {
        zeroOffset = getEncoderTicks();
        currPos = 0;
        lastPos = 0;
        setServosPower(0.0);
        turretState = TurretState.AIMING;
    }

    private void aim(double deltaTime) {
        int transformedTargetPosition = (int) targetHeadingToTargetPos(goalHeading);
        double maxSafe = RobotConfig.MAX_TURRET_TICKS
                - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;

        if (!isValid(transformedTargetPosition)) {
            emergencyUnWind(transformedTargetPosition > maxSafe, deltaTime);
            return;
        }
        activeTargetTicks = transformedTargetPosition;

        double tickError = transformedTargetPosition - currPos;
        double Pterm = kP * tickError;
        double Dterm = 0;
        double Fterm = -kF * ShooterConfig.currentRobotAngularVel;
        double Sterm = kS * Math.tanh(tickError / smoothing);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        power = Range.clip(Pterm + Dterm + Fterm + Sterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);

        setSafePower(power);
    }

    public void holdPos(double targetTick, boolean movingTarget) {
        double deltaTime = timer.seconds();
        double tickError = targetTick - currPos;
        double Pterm = kP * tickError;
        double Dterm = 0;
        double Sterm = kS * Math.signum(tickError);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        if (Math.abs(tickError) < RobotConfig.TURRET_TICK_TOLERANCE) {
            power = 0.0;
        } else {
            if (movingTarget) {
                power = Range.clip(Sterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
            } else {
                power = Range.clip(Pterm + Dterm + Sterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
            }

        }
        timer.reset();
        setSafePower(power);
    }

    private void emergencyUnWind(boolean decrease, double deltaTime) {
        boolean startingUnwind = turretState != TurretState.UNWINDING;
        double candidateHeading = continuousTargetHeading;

        if (startingUnwind) {
            candidateHeading += decrease ? -360.0 : 360.0;
        } else {
            //update the live target on chosen revolution
            targetHeadingToTargetPos(goalHeading);
            candidateHeading = continuousTargetHeading;
        }

        int unwindTarget = (int) Math.round(
                candidateHeading / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);

        if (!isValid(unwindTarget)) {
            power = 0.0;
            activeTargetTicks = Double.NaN;
            turretState = TurretState.AIMING;
            setSafePower(0.0);
            return;
        }

        continuousTargetHeading = candidateHeading;
        activeTargetTicks = unwindTarget;
        turretState = TurretState.UNWINDING;


        double tickError = unwindTarget - currPos;
        if (Math.abs(tickError) < RobotConfig.TURRET_UNWIND_TICK_TOLERANCE) {
            turretState = TurretState.AIMING;
            aim(deltaTime);
            return;
        }
        double Pterm = kP * tickError;
        double unwindPterm = unwindKP * tickError;
        double Dterm = 0;
        double Fterm = -kF * ShooterConfig.currentRobotAngularVel;
        double Sterm = kS * Math.signum(tickError);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        power = Range.clip(Pterm + Dterm + unwindPterm,
                -RobotConfig.MAX_TURRET_POWER,
                RobotConfig.MAX_TURRET_POWER);
        setSafePower(power);
    }


    // target heading (0-360), goes to a continous encoder position that isnt limited/ teleports
    private double targetHeadingToTargetPos(double targetHeading) {
        targetTurretHeading = targetHeading - ShooterConfig.currentRobotHeading;
        if (Double.isNaN(continuousTargetHeading)) {
            continuousTargetHeading = Math.IEEEremainder(targetTurretHeading, 360.0);
        } else {
            continuousTargetHeading += Math.IEEEremainder(targetTurretHeading - continuousTargetHeading, 360.0);
        }
        return Math.round(continuousTargetHeading / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);
    }

    private Integer continousHeadingToTick(double continuousTargetHeading) {
        return (int) (continuousTargetHeading / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);
    }

    private Integer transformTickToValidRange(int tickINT) {
        if (isValid(tickINT)) return tickINT;
        double tick = (double) tickINT;
        if (tick < RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE) {
            for (int i = 0; i < 10; ++i) {
                tick += RobotConfig.TURRET_TICKS_PER_REV;
                if (isValid(tick)) {
                    return (int) tick;
                }
            }
        } else {
            for (int i = 0; i < 10; ++i) {
                tick -= RobotConfig.TURRET_TICKS_PER_REV;
                if (isValid(tick)) {
                    return (int) tick;
                }
            }
        }
        return null;
    }

    private void relocalizeIfLimitHit(boolean hallEffectIsPressed, boolean hallEffectWasPressed) {
        if (hallEffectIsPressed && !hallEffectWasPressed) {
            zeroOffset = rawPos + RobotConfig.HALL_TO_ZERO_OFFSET_TICKS;
            currPos = rawPos - zeroOffset;
            lastPos = currPos;
        }
    }

    private void setSafePower(double power) {
        if ((power > 0 && currPos >= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)
                || (power < 0 && currPos <= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)) {
            power = 0;
        }
        setServosPower(power);
    }

    public void setManualTurret() {
        turretState = TurretState.MANUAL;
    }
    public void setAutoTurret() {
        continuousTargetHeading =
                currPos / RobotConfig.TURRET_TICKS_PER_REV * 360.0;

        lastPos = currPos;
        timer.reset();

        turretState = TurretState.AIMING;
    }
    public void manualSetPowerSafe(double power, double targetPos) {
        if (power == 0) {
            holdPos(targetPos, false);
        } else {
            setSafePower(power);
        }
    }

    // if the tick is within the allowed range
    private boolean isValid(double tick) {
        return tick >= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE
                && tick <= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
    }

    public boolean goodTurretConfig() {
        return turretState == TurretState.AIMING
                && Math.abs(currPos - activeTargetTicks)
                < RobotConfig.TURRET_SHOOTING_TICK_TOLERANCE;
    }
    public double getCurrPos() {
        return currPos;
    }
    public double getActiveTargetTicks() {
        return activeTargetTicks;
    }
    public void stopTurret() {
        setServosPower(0.0);
    }
    public TurretState getTurretState() {
        return turretState;
    }

    public void manualReZero() {
        rawPos = getEncoderTicks();
        zeroOffset = rawPos;
        currPos = 0;
        lastPos = 0;
        continuousTargetHeading = 0;
        if (turretState == TurretState.LOCALIZING) {
            turretState = TurretState.AIMING;
        }
    }

    public void holdZero() {
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        holdPos(0, false);
        lastPos = currPos;
    }

    // ---------------- Limelight lock-on ----------------
    // Slow on purpose. A cable runs to the top, so the turret only turns between RobotConfig's measured
    // MIN_TURRET_TICKS and MAX_TURRET_TICKS (less TURRET_LIMIT_TICK_TOLERANCE). Nothing here drives it
    // outside that.
    public static double llKP = 0.004;          // power per degree off
    public static double llKS = 0.07;           // enough to get it moving (the AIMING kS is 0.085)
    public static double llMaxPower = 0.15;
    public static double llLockedDegrees = 1.5; // stop inside this...
    public static double llUnlockDegrees = 3.0; // ...and only start again past this, so it doesn't jiggle
    public static double llSearchPower = 0.1;
    public static double llCameraPitchDegrees = 62.6; // CAD: the Limelight on the turret looks this far up
    public static double llAimOffsetDegrees = 0;      // trim, right positive, if shots land to one side
    public static int llDirection = 1;           // flip to -1 if the turret turns away from the tag
    private final PositionHistory positionHistory = new PositionHistory();
    private double llTargetTicks = Double.NaN;
    private boolean llLocked = false;
    private int llSearchDirection = 1;

    public static double ticksPerDegree() {
        return RobotConfig.TURRET_TICKS_PER_REV / 360.0;
    }

    public static double travelLowTicks() {
        return RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
    }

    public static double travelHighTicks() {
        return RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
    }

    /**
     * Where the turret should be, in ticks, when the camera on it saw the hive turnDegrees to the right
     * (RedHiveTags.turnDegrees) while the turret was at turretTicks. Ticks grow turning left.
     */
    public static double limelightTargetTicks(double turnDegrees, double turretTicks) {
        double leftDegrees = -(turnDegrees + llAimOffsetDegrees) * llDirection;
        return turretTicks + leftDegrees * ticksPerDegree();
    }

    /**
     * The same direction (this position or whole turns either way) that is inside the travel and
     * nearest to where the turret is now; if none is inside, the nearest end.
     */
    public static double reachableTicks(double target, double here, double low, double high) {
        double rev = RobotConfig.TURRET_TICKS_PER_REV;
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double t = target + k * rev;
            if (t >= low && t <= high && (Double.isNaN(best) || Math.abs(t - here) < Math.abs(best - here))) {
                best = t;
            }
        }
        return Double.isNaN(best) ? Range.clip(target, low, high) : best;
    }

    /** True if the turret can point this way (this position or whole turns either way) inside its travel. */
    public static boolean isReachable(double targetTicks) {
        double low = travelLowTicks();
        double high = travelHighTicks();
        double aim = reachableTicks(targetTicks, low, low, high);
        return Math.abs(Math.IEEEremainder(aim - targetTicks, RobotConfig.TURRET_TICKS_PER_REV)) < 1e-6;
    }

    /** Slow power for an error in degrees; 0 inside the deadband. */
    public static double limelightPower(double errorDegrees, boolean locked) {
        double deadband = locked ? llUnlockDegrees : llLockedDegrees;
        if (Math.abs(errorDegrees) < deadband) {
            return 0;
        }
        return Range.clip(llKP * errorDegrees + llKS * Math.signum(errorDegrees), -llMaxPower, llMaxPower);
    }

    /**
     * Aim at the hive from a Limelight frame. turnDegrees is RedHiveTags.redHiveTurnDegrees of a NEW
     * frame, or NaN when there is no new frame (the turret keeps going to the last target).
     * frameAgeSeconds is how old the picture is (capture + targeting latency + staleness): the turn is
     * added to where the turret was when the picture was taken. Returns true while locked on.
     */
    public boolean aimWithLimelight(double turnDegrees, double frameAgeSeconds) {
        readPosition();
        if (!Double.isNaN(turnDegrees)) {
            double then = positionHistory.at(nowSeconds() - Math.max(0, frameAgeSeconds));
            llTargetTicks = limelightTargetTicks(turnDegrees, Double.isNaN(then) ? currPos : then);
        }
        if (Double.isNaN(llTargetTicks)) {
            llLocked = false;
            setServosPower(0.0);
            return false;
        }
        return aimAtTicks(llTargetTicks);
    }

    /** Forget the last Limelight target (e.g. the driver let go). */
    public void clearLimelightTarget() {
        llTargetTicks = Double.NaN;
        llLocked = false;
    }

    /**
     * Turret position (ticks) that points at a spot dx, dy inches away on the field, for a robot facing
     * headingDegrees. The turret's zero faces the robot's front and its ticks grow turning left, as in
     * targetHeadingToTargetPos. Use with aimAtTicks, which keeps it inside the travel.
     */
    public static double ticksToward(double dx, double dy, double headingDegrees) {
        double turretDegrees = Math.IEEEremainder(Math.toDegrees(Math.atan2(dy, dx)) - headingDegrees, 360.0);
        return turretDegrees * ticksPerDegree();
    }

    /** Turn slowly to a turret position, kept inside the travel. Returns true when there. */
    public boolean aimAtTicks(double targetTicks) {
        readPosition();
        double aim = reachableTicks(targetTicks, currPos, travelLowTicks(), travelHighTicks());
        double power = limelightPower((aim - currPos) / ticksPerDegree(), llLocked);
        llLocked = power == 0;
        setTravelSafePower(power);
        return llLocked && isReachable(targetTicks);
    }

    /** True if the last Limelight target is outside the travel, so the turret is waiting at an end. */
    public boolean limelightTargetOutOfReach() {
        return !Double.isNaN(llTargetTicks) && !isReachable(llTargetTicks);
    }

    /** No tag seen: sweep slowly from end to end of the travel to find one. */
    public void searchForTarget() {
        readPosition();
        llSearchDirection = sweepDirection(currPos, travelLowTicks(), travelHighTicks(), llSearchDirection);
        clearLimelightTarget();
        setTravelSafePower(llSearchPower * llSearchDirection);
    }

    /** Keeps sweeping the same way until an end of the travel, then turns back. */
    public static int sweepDirection(double here, double low, double high, int direction) {
        if (here >= high) {
            return -1;
        }
        if (here <= low) {
            return 1;
        }
        return direction;
    }

    public double getLimelightTargetTicks() {
        return llTargetTicks;
    }

    /** True while the Limelight aim has stopped inside its deadband (or is waiting at an end). */
    public boolean isLimelightSettled() {
        return llLocked;
    }

    private void readPosition() {
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        positionHistory.record(nowSeconds(), currPos);
    }

    /** Seconds on a steady clock; package-private so a simulation can run its own time. */
    static DoubleSupplier clockSeconds = () -> System.nanoTime() / 1e9;

    private static double nowSeconds() {
        return clockSeconds.getAsDouble();
    }

    private void setTravelSafePower(double power) {
        if ((power > 0 && currPos >= travelHighTicks()) || (power < 0 && currPos <= travelLowTicks())) {
            power = 0;
        }
        setServosPower(power);
    }

    private double getEncoderTicks() {
        return -turretEncoder.getCurrentPosition();
    }

    private void setServosPower(double power) {
        turretServo.setPower(power);
        turretServo2.setPower(power);
    }
}
