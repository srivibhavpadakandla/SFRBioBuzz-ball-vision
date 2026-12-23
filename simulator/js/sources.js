/**
 * A copy of auto/FixedSources.java: the garden and the two flowers on our side, where POLLEN waits
 * when a match starts. The method names and their order match the Java.
 */
import {instant, lazy, sequential, until} from './commands.js';

const MIN_SECONDS_AT_GARDEN = 1;
const APPROACH_SECONDS = 8;

export class FixedSources {
    constructor(auto) {
        this.auto = auto;
        this.cfg = auto.cfg;
        this.gardenIsDry = false;
        this.gardenTaken = 0;
        // In the order they're visited, each with the shooting spot beside it. The park side's outside
        // spot, not its inside one: there the robot's wide side is about 2 in from the centre line.
        this.flowers = [
            {name: 'park flower', pre: auto.preParkFlowerPt, shootSpot: auto.shootNotGardenSideOutside,
                collect: () => auto.getParkFlowerUntilFull(), taken: 0, isDone: false},
            {name: 'garden flower', pre: auto.preGardenFlowerPt, shootSpot: auto.shootGardenSideInside,
                collect: () => auto.getGardenFlowerUntilFull(), taken: 0, isDone: false},
        ];
    }

    gardenComesFirst() {
        if (!this.cfg.GARDEN_FIRST || this.gardenIsDry) {
            return false;
        }
        const auto = this.auto;
        const spot = this.spotAfterGarden();
        const driving = (distance(auto.follower.pose(), auto.preGetGarden) + distance(auto.preGetGarden, spot))
            / this.cfg.DRIVE_SPEED;
        return this.secondsToCollect(spot) - driving >= MIN_SECONDS_AT_GARDEN;
    }

    /** With a part load, only on the last trip: earlier it costs a whole trip. Never once the garden is dry. */
    shouldUseGarden() {
        const auto = this.auto;
        const held = auto.storage.getAmt();
        if (this.gardenIsDry) {
            return false;
        }
        if (held === 0) {
            return true;
        }
        if (!this.cfg.TOP_UP_ON_LAST_TRIP || held >= this.cfg.CAPACITY || auto.mustGoBack()) {
            return false;
        }
        const leftAfterShooting = auto.secondsToCollect() - this.cfg.SHOOT_SECONDS
            - distance(auto.follower.pose(), auto.shootSpot) / this.cfg.DRIVE_SPEED;
        return leftAfterShooting < this.cfg.MIN_TRIP_SECONDS;
    }

    /** What the other autos do. Stops early if there's no time left for it. */
    collectFromGarden() {
        const auto = this.auto;
        let before = 0;
        return sequential(
            instant(() => {
                auto.doing = 'collecting from the garden';
                auto.shootSpot = this.spotAfterGarden();
                before = auto.storage.getAmt();
                auto.note(before > 0 ? 'garden top-up' : 'garden instead', `holding ${before}, camera: ${auto.vision.getStatus()}`);
            }),
            until(this.cfg.GARDEN_FIRST ? auto.getGardenUntilQuiet(this.cfg.GARDEN_DRY_SECONDS)
                : auto.getGardenUntilFull(), () => auto.mustGoBack()),
            instant(() => {
                auto.intakeWanted = false;
                this.gardenTaken += Math.max(0, auto.storage.getAmt() - before);
                // It has given all it started with, or the robot waited with room to spare and nothing came
                const waitedForNothing = this.cfg.GARDEN_FIRST && !auto.isFull() && !auto.mustGoBack();
                if (!this.gardenIsDry && (this.hasGivenAll(this.gardenTaken) || waitedForNothing)) {
                    this.gardenIsDry = true;
                    auto.note('garden dry', `left holding ${auto.storage.getAmt()}`);
                }
            }),
        );
    }

    /** The first flower that still has balls and that there's time to visit, or null. */
    nextFlower() {
        if (!this.cfg.USE_FLOWERS) {
            return null;
        }
        const pose = this.auto.follower.pose();
        return this.flowers.find(flower => {
            const driving = (distance(pose, flower.pre) + distance(flower.pre, flower.shootSpot)) / this.cfg.DRIVE_SPEED;
            return !flower.isDone && this.secondsToCollect(flower.shootSpot) - driving >= this.cfg.FLOWER_SECONDS;
        }) ?? null;
    }

    /** Drives up first: the team's flower routine gives up 4 seconds after it starts. */
    collectFromFlower(flower) {
        const auto = this.auto;
        let before = 0;
        return sequential(
            instant(() => {
                auto.doing = `collecting from the ${flower.name}`;
                auto.shootSpot = flower.shootSpot;
                before = auto.storage.getAmt();
                auto.note('flower', `${flower.name}, holding ${before}`);
            }),
            until(sequential(auto.driveTo(flower.pre, APPROACH_SECONDS), flower.collect()), () => auto.mustGoBack()),
            instant(() => {
                auto.intakeWanted = false;
                flower.taken += Math.max(0, auto.storage.getAmt() - before);
                flower.isDone = !auto.isFull() || this.hasGivenAll(flower.taken);
            }),
        );
    }

    /** Where to shoot a load from the garden: beside the park flower when that is the next stop. */
    spotAfterGarden() {
        return this.cfg.USE_FLOWERS && !this.flowers[0].isDone
            ? this.auto.shootNotGardenSideOutside : this.auto.shootGardenSideInside;
    }

    /** The shooting spot nearest the robot, for a trip that could end anywhere. */
    nearestShootSpot() {
        const auto = this.auto;
        const pose = auto.follower.pose();
        return distance(pose, auto.shootNotGardenSideOutside) < distance(pose, auto.shootGardenSideInside)
            ? auto.shootNotGardenSideOutside : auto.shootGardenSideInside;
    }

    secondsToCollect(shootSpot) {
        const auto = this.auto;
        return auto.budget.untilShooting(auto.autoTimer.seconds(), distance(shootSpot, auto.parkBottom));
    }

    hasGivenAll(taken) {
        return this.cfg.SOURCE_BALLS > 0 && taken >= this.cfg.SOURCE_BALLS;
    }
}

const distance = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
