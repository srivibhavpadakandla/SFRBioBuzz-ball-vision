package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Storage;
import org.firstinspires.ftc.teamcode.robot.helperClasses.ResultLog;

/**
 * Compares how many balls you feed the intake with how many the robot counts coming in.
 * Hold the left trigger to run the intake. Press A each time you roll a ball at it.
 * After four, hold X to run them back out, then press Y. B: save the totals and start again.
 */
@TeleOp(name = "Intake Count Test", group = "Tests")
public class IntakeCountTest extends OpMode {
    public static int NEEDED = 9;
    public static int OUT_OF = 10;

    private final RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Storage storage;
    private ResultLog results;
    private int lastAmount = 0;
    private int fed = 0;
    private int counted = 0;

    @Override
    public void init() {
        robot.init(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        storage = new Storage(robot, new Lights(robot.light));
        results = new ResultLog("intake");
    }

    @Override
    public void loop() {
        storage.readBeamBreaks();
        intake.updateIntake(false, gamepad1.left_trigger > RobotConfig.TRIGGER_THRESHOLD, gamepad1.x);
        counted += Math.max(0, storage.getAmt() - lastAmount); // balls running back out don't count
        lastAmount = storage.getAmt();
        if (gamepad1.aWasPressed()) {
            fed++;
        }
        if (gamepad1.yWasPressed()) {
            storage.resetAmt();
            lastAmount = storage.getAmt();
        }
        if (gamepad1.bWasPressed()) {
            save();
            fed = 0;
            counted = 0;
        }
        telemetry.addLine("Left trigger: intake.  A: I fed a ball.  X: run them out, then Y.  B: save and restart.");
        telemetry.addData("fed / counted", "%d / %d", fed, counted);
        telemetry.addData("pass mark", verdict());
        telemetry.addData("balls the robot thinks it holds", storage.getAmt());
        telemetry.addData("results", results.getStatus());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.setIntakePower(0.0);
        save();
        results.close();
    }

    private String verdict() {
        String mark = NEEDED + " counted of " + OUT_OF + " fed";
        if (counted > fed) {
            return mark + ": counted MORE than fed, so a ball was counted twice (or A was missed)";
        }
        if (fed < OUT_OF) {
            return mark + ": feed " + (OUT_OF - fed) + " more";
        }
        return mark + (counted * OUT_OF >= fed * NEEDED ? ": MET" : ": NOT MET");
    }

    private void save() {
        if (fed > 0 || counted > 0) {
            results.add("intake", "fed " + fed + ", counted " + counted + ", " + verdict());
        }
    }
}
