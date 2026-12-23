package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.BallVisionConfig;

/**
 * The garden and the two flowers on our side, where POLLEN waits when a match starts: when the
 * vision autos go to each, and where they shoot the load from. simulator/js/sources.js is a copy
 * from before the team's own garden and flower stops changed.
 */
final class FixedSources {
    private static final double MIN_SECONDS_AT_GARDEN = 1;

    static final class Flower {
        final String name;
        final Pose pre;
        final Pose shootSpot;
        int taken = 0;
        boolean isDone = false;

        Flower(String name, Pose pre, Pose shootSpot) {
            this.name = name;
            this.pre = pre;
            this.shootSpot = shootSpot;
        }
    }

    private final VisionAutoBase auto;
    private final Flower parkFlower;
    private final Flower[] flowers;
    private int gardenTaken = 0;
    boolean gardenIsDry = false;

    /** @param auto with its poses already set */
    FixedSources(VisionAutoBase auto) {
        this.auto = auto;
        // In the order they're visited, each with the shooting spot beside it. The park side's outside
        // spot, not its inside one: there the robot's wide side is about 2 in from the centre line.
        parkFlower = new Flower("park flower", auto.preParkFlowerPt, auto.shootNotGardenSideOutside);
        flowers = new Flower[] {parkFlower,
                new Flower("garden flower", auto.preGardenFlowerPt, auto.shootGardenSideInside)};
    }

    boolean gardenComesFirst() {
        if (!BallVisionConfig.GARDEN_FIRST || gardenIsDry) {
            return false;
        }
        Pose spot = spotAfterGarden();
        double driving = (distance(auto.drivetrain.follower.pose(), auto.preGetGarden)
                + distance(auto.preGetGarden, spot)) / BallVisionConfig.DRIVE_SPEED;
        return secondsToCollect(spot) - driving >= MIN_SECONDS_AT_GARDEN;
    }

    /** With a part load, only on the last trip: earlier it costs a whole trip. Never once the garden is dry. */
    boolean shouldUseGarden() {
        int held = auto.storage.getAmt();
        if (gardenIsDry) {
            return false;
        }
        if (held == 0) {
            return true;
        }
        if (!BallVisionConfig.TOP_UP_ON_LAST_TRIP || held >= BallVisionConfig.CAPACITY || auto.mustGoBack()) {
            return false;
        }
        double leftAfterShooting = auto.secondsToCollect() - BallVisionConfig.SHOOT_SECONDS
                - distance(auto.drivetrain.follower.pose(), auto.shootSpot) / BallVisionConfig.DRIVE_SPEED;
        return leftAfterShooting < BallVisionConfig.MIN_TRIP_SECONDS;
    }

    /** What the other autos do. Stops early if there's no time left for it. */
    Command collectFromGarden() {
        final int[] before = {0};
        return sequential(
                auto.run(() -> {
                    auto.shootSpot = spotAfterGarden();
                    before[0] = auto.storage.getAmt();
                    auto.note(before[0] > 0 ? "garden top-up" : "garden instead",
                            "holding " + before[0] + ", camera: " + auto.vision.getStatus(), true);
                }),
                (BallVisionConfig.GARDEN_FIRST ? auto.getGardenUntilQuiet(BallVisionConfig.GARDEN_DRY_SECONDS)
                        : auto.getGardenUntilFull()).until(auto::mustGoBack),
                auto.run(() -> {
                    auto.intakeWanted = false;
                    auto.intake.retractRamp(); // in case it was stopped part way
                    gardenTaken += Math.max(0, auto.storage.getAmt() - before[0]);
                    // It has given all it started with, or the robot waited with room to spare and nothing came
                    boolean waitedForNothing = BallVisionConfig.GARDEN_FIRST && !auto.isFull() && !auto.mustGoBack();
                    if (!gardenIsDry && (hasGivenAll(gardenTaken) || waitedForNothing)) {
                        gardenIsDry = true;
                        auto.note("garden dry", "left holding " + auto.storage.getAmt(), false);
                    }
                })
        );
    }

    /** The first flower that still has balls and that there's time to visit, or null. */
    Flower nextFlower() {
        if (!BallVisionConfig.USE_FLOWERS) {
            return null;
        }
        Pose pose = auto.drivetrain.follower.pose();
        for (Flower flower : flowers) {
            double driving = (distance(pose, flower.pre) + distance(flower.pre, flower.shootSpot))
                    / BallVisionConfig.DRIVE_SPEED;
            if (!flower.isDone && secondsToCollect(flower.shootSpot) - driving >= BallVisionConfig.FLOWER_SECONDS) {
                return flower;
            }
        }
        return null;
    }

    /** The team's own flower stop, which drives up nose first. Stops early if there's no time left for it. */
    Command collectFromFlower(Flower flower) {
        final int[] before = {0};
        return sequential(
                auto.run(() -> {
                    auto.shootSpot = flower.shootSpot;
                    before[0] = auto.storage.getAmt();
                    auto.note("flower", flower.name + ", holding " + before[0], false);
                }),
                (flower == parkFlower ? auto.getParkFlowerUntilFull() : auto.getGardenFlowerUntilFull())
                        .until(auto::mustGoBack),
                auto.run(() -> {
                    auto.intakeWanted = false;
                    auto.intake.retractRamp(); // in case it was stopped part way
                    flower.taken += Math.max(0, auto.storage.getAmt() - before[0]);
                    flower.isDone = !auto.isFull() || hasGivenAll(flower.taken);
                })
        );
    }

    /** Where to shoot a load from the garden: beside the park flower when that is the next stop. */
    private Pose spotAfterGarden() {
        return BallVisionConfig.USE_FLOWERS && !parkFlower.isDone
                ? auto.shootNotGardenSideOutside : auto.shootGardenSideInside;
    }

    /** The shooting spot nearest the robot, for a trip that could end anywhere. */
    Pose nearestShootSpot() {
        Pose pose = auto.drivetrain.follower.pose();
        return distance(pose, auto.shootNotGardenSideOutside) < distance(pose, auto.shootGardenSideInside)
                ? auto.shootNotGardenSideOutside : auto.shootGardenSideInside;
    }

    double secondsToCollect(Pose shootSpot) {
        return auto.budget.untilShooting(auto.autoTimer.seconds(), distance(shootSpot, auto.parkBottom));
    }

    private static boolean hasGivenAll(int taken) {
        return BallVisionConfig.SOURCE_BALLS > 0 && taken >= BallVisionConfig.SOURCE_BALLS;
    }

    private static double distance(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }
}
