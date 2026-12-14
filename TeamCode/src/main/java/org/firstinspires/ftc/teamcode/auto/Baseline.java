package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

/**
 * The auto that uses no camera: shoot the preload, then the garden, the park flower and the garden
 * flower, shooting after each, then park. "Full Auto" runs it, and so do the vision autos when
 * their camera isn't working at the start.
 */
final class Baseline {
    private Baseline() {
    }

    static Command routine(AutoBase auto) {
        return sequential(
                //shoot preload
                auto.toGardenSideShootInside(),
                auto.shootCycle(),

                //get garden
                auto.getGardenUntilFull(),

                //shoot the garden load
                auto.toParkSideShootOutside(),
                auto.shootCycle(),

                //get park flower
                auto.getParkFlowerUntilFull(),

                //shoot park flower load
                auto.toParkSideShootInside(),
                auto.shootCycle(),

                //get the garden flower
                auto.getGardenFlowerUntilFull(),

                //to garden side to shoot garden flower load
                auto.toGardenSideShootInside(),
                auto.shootCycle(),

                //park to bottom
                auto.toParkBottom(),
                auto.end()
        );
    }
}
