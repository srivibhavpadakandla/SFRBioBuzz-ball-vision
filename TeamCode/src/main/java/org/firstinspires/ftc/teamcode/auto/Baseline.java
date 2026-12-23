package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

/**
 * The auto that doesn't look for balls: shoot the preload, then the garden, then the park flower,
 * shooting after each from the side the hive is tipped to, then park. "Full Auto" runs it, and so do
 * the vision autos when their camera isn't working at the start.
 */
final class Baseline {
    private Baseline() {
    }

    static Command routine(AutoBase auto) {
        return sequential(
                //shoot preload
                auto.hiveVisionCheckX3(),
                lazy(auto::toShootInsideOrWait),
                auto.shootCycle(),

                //get garden
                auto.getGardenUntilFull(),

                //shoot the garden load
                auto.hiveVisionCheckX3(),
                lazy(auto::toShootInsideOrWait),
                auto.shootCycle(),

                //get the park flower
                auto.getParkFlowerUntilFull(),

                //to side to shoot park flower load
                auto.hiveVisionCheckX3(),
                lazy(auto::toShootInsideOrWait),
                auto.shootCycle(),

                //park
                auto.toParkTop(),
                auto.end()
        );
    }
}
