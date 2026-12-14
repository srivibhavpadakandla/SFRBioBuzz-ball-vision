/**
 * Line-for-line JavaScript copies of the robot's Java helper classes in
 * TeamCode/.../robot/helperClasses. If you change the Java, change this the same way:
 * test/port.test.js compares the two on a few hundred recorded cases.
 */

export const toRadians = degrees => degrees * Math.PI / 180;
export const toDegrees = radians => radians * 180 / Math.PI;

/** Java's Math.IEEEremainder: rounds the quotient to the nearest whole number, halves to even. */
export function ieeeRemainder(x, y) {
    if (!Number.isFinite(x) || Number.isNaN(y) || y === 0) {
        return NaN;
    }
    if (!Number.isFinite(y)) {
        return x;
    }
    const quotient = x / y;
    const isHalf = Math.abs(quotient - Math.trunc(quotient)) === 0.5;
    return x - (isHalf ? 2 * Math.round(quotient / 2) : Math.round(quotient)) * y;
}

/** BallLocator.java */
export class BallLocator {
    constructor(cameraHeight, cameraPitchUp, cameraForward, cameraLeft, cameraYawLeft) {
        this.cameraHeight = cameraHeight;
        this.pitch = toRadians(cameraPitchUp);
        this.yaw = toRadians(cameraYawLeft);
        this.cameraForward = cameraForward;
        this.cameraLeft = cameraLeft;
    }

    toRobot(right, up, ballRadius) {
        const depth = this.floorDepth(right, up, ballRadius);
        if (Number.isNaN(depth)) {
            return null;
        }
        const ahead = depth * (Math.cos(this.pitch) - Math.sin(this.pitch) * up);
        const left = -depth * right;
        return [
            this.cameraForward + ahead * Math.cos(this.yaw) - left * Math.sin(this.yaw),
            this.cameraLeft + ahead * Math.sin(this.yaw) + left * Math.cos(this.yaw),
        ];
    }

    floorDepth(right, up, ballRadius) {
        const rayForward = Math.cos(this.pitch) - Math.sin(this.pitch) * up;
        const rayUp = Math.sin(this.pitch) + Math.cos(this.pitch) * up;
        const drop = this.cameraHeight - ballRadius;
        if (!(rayUp < 0 && rayForward > 0 && drop > 0) || Number.isNaN(right + this.yaw)) {
            return NaN;
        }
        return drop / -rayUp;
    }

    static sizeDepth(sizeInPicture, ballRadius) {
        return 2 * ballRadius / sizeInPicture;
    }

    toView(fromRobot, ballRadius) {
        const forward = fromRobot[0] - this.cameraForward;
        const left = fromRobot[1] - this.cameraLeft;
        const ahead = forward * Math.cos(this.yaw) + left * Math.sin(this.yaw);
        const aside = -forward * Math.sin(this.yaw) + left * Math.cos(this.yaw);
        const up = ballRadius - this.cameraHeight;
        const depth = ahead * Math.cos(this.pitch) + up * Math.sin(this.pitch);
        if (!(depth > 0)) {
            return null;
        }
        return [-aside / depth, (-ahead * Math.sin(this.pitch) + up * Math.cos(this.pitch)) / depth];
    }

    static solveAim(right, up, cameraHeight, cameraForward, cameraLeft, ballForward, ballLeft, ballRadius) {
        const forward = ballForward - cameraForward;
        const left = ballLeft - cameraLeft;
        const drop = cameraHeight - ballRadius;
        const below = Math.atan2(drop, Math.hypot(forward, left));
        const sine = Math.sin(below) * Math.sqrt(1 + right * right + up * up) / Math.sqrt(1 + up * up);
        if (!(drop > 0 && forward > 0 && sine <= 1)) {
            return null;
        }
        const pitch = -Math.asin(sine) - Math.atan(up);
        const rayForward = Math.cos(pitch) - Math.sin(pitch) * up;
        const yaw = Math.atan2(left, forward) - Math.atan2(-right, rayForward);
        return [toDegrees(pitch), toDegrees(yaw)];
    }

    static toField(fromRobot, robotX, robotY, headingDegrees) {
        const angle = toRadians(headingDegrees);
        return [
            robotX + fromRobot[0] * Math.cos(angle) - fromRobot[1] * Math.sin(angle),
            robotY + fromRobot[0] * Math.sin(angle) + fromRobot[1] * Math.cos(angle),
        ];
    }

    static fromField(x, y, robotX, robotY, headingDegrees) {
        const angle = toRadians(headingDegrees);
        const dx = x - robotX;
        const dy = y - robotY;
        return [dx * Math.cos(angle) + dy * Math.sin(angle), -dx * Math.sin(angle) + dy * Math.cos(angle)];
    }
}

/** BallMap.java. A ball is {id, x, y}; view is a function (x, y) => boolean. */
export class BallMap {
    static FOLLOW_WEIGHT = 0.6;

    constructor(sameBallRadius, hitsToConfirm, missesToDrop, forgetAfterSeconds) {
        this.sameBallRadius = sameBallRadius;
        this.hitsToConfirm = hitsToConfirm;
        this.missesToDrop = missesToDrop;
        this.forgetAfterSeconds = forgetAfterSeconds;
        this.skipped = [];
        this.tracks = [];
        this.nextId = 1;
    }

    update(seen, nowSeconds, view) {
        const unmatched = [...this.tracks];
        const next = [];
        for (const spot of seen) {
            const match = BallMap.closest(unmatched, spot[0], spot[1], this.sameBallRadius);
            if (match === null) {
                next.push({ball: {id: this.nextId++, x: spot[0], y: spot[1]}, hits: 1, misses: 0, lastSeen: nowSeconds});
                continue;
            }
            unmatched.splice(unmatched.indexOf(match), 1);
            const weight = match.hits < this.hitsToConfirm ? 1.0 / (match.hits + 1) : BallMap.FOLLOW_WEIGHT;
            const moved = {
                id: match.ball.id,
                x: match.ball.x + weight * (spot[0] - match.ball.x),
                y: match.ball.y + weight * (spot[1] - match.ball.y),
            };
            next.push({ball: moved, hits: match.hits + 1, misses: 0, lastSeen: nowSeconds});
        }
        for (const old of unmatched) {
            const misses = old.misses + (view(old.ball.x, old.ball.y) ? 1 : 0);
            if (misses < this.missesToDrop && nowSeconds - old.lastSeen <= this.forgetAfterSeconds) {
                next.push({ball: old.ball, hits: old.hits, misses, lastSeen: old.lastSeen});
            }
        }
        this.tracks = next;
    }

    balls() {
        return this.tracks
            .filter(track => track.hits >= this.hitsToConfirm && !this.isSkipped(track.ball))
            .map(track => track.ball);
    }

    get(id) {
        return this.balls().find(ball => ball.id === id) ?? null;
    }

    collected(intakeX, intakeY, within) {
        const gone = BallMap.closest(this.tracks, intakeX, intakeY, within);
        this.tracks = this.tracks.filter(track => track !== gone);
    }

    skip(ball) {
        this.skipped.push([ball.x, ball.y]);
    }

    isSkipped(ball) {
        return this.skipped.some(spot => Math.hypot(spot[0] - ball.x, spot[1] - ball.y) <= this.sameBallRadius);
    }

    static closest(candidates, x, y, limit) {
        let best = null;
        let bestDistance = limit;
        for (const track of candidates) {
            const distance = Math.hypot(track.ball.x - x, track.ball.y - y);
            if (distance <= bestDistance) {
                best = track;
                bestDistance = distance;
            }
        }
        return best;
    }
}

/** BallRoute.java. legs is {fromStart(ball), toHome(ball)} in inches, Infinity if unreachable. */
export class BallRoute {
    static MOST_CONSIDERED = 7;

    static straight(start, home) {
        return {
            fromStart: ball => Math.hypot(ball.x - start[0], ball.y - start[1]),
            toHome: ball => Math.hypot(ball.x - home[0], ball.y - home[1]),
        };
    }

    constructor(inchesPerSecond, secondsPerBall, shootSeconds) {
        this.inchesPerSecond = inchesPerSecond;
        this.secondsPerBall = secondsPerBall;
        this.shootSeconds = shootSeconds;
    }

    best(balls, start, legs, carried, capacity, secondsLeft) {
        const near = [...balls]
            .sort((a, b) => Math.hypot(a.x - start[0], a.y - start[1]) - Math.hypot(b.x - start[0], b.y - start[1]))
            .slice(0, BallRoute.MOST_CONSIDERED);
        const options = near.filter(ball => legs.fromStart(ball) < Infinity);
        const room = capacity - carried;
        let best = [];
        let bestRate = 0;
        const extend = (route, last, seconds) => {
            if (route.length >= room) {
                return;
            }
            for (const ball of options) {
                if (route.includes(ball)) {
                    continue;
                }
                const drive = last === null ? legs.fromStart(ball) : Math.hypot(ball.x - last.x, ball.y - last.y);
                const time = seconds + drive / this.inchesPerSecond + this.secondsPerBall;
                const timeHome = time + legs.toHome(ball) / this.inchesPerSecond;
                if (!(timeHome <= secondsLeft)) {
                    continue;
                }
                const longer = [...route, ball];
                const rate = (carried + longer.length) / (timeHome + this.shootSeconds);
                if (rate > bestRate) {
                    bestRate = rate;
                    best = longer;
                }
                extend(longer, ball, time);
            }
        };
        extend([], null, 0);
        return best;
    }
}

/** AutoBudget.java */
export class AutoBudget {
    constructor(autoSeconds, shootSeconds, spareSeconds, inchesPerSecond) {
        this.autoSeconds = autoSeconds;
        this.shootSeconds = shootSeconds;
        this.spareSeconds = spareSeconds;
        this.inchesPerSecond = inchesPerSecond;
    }

    untilShooting(elapsed, shootToParkInches) {
        return this.autoSeconds - elapsed - this.shootSeconds - this.spareSeconds
            - shootToParkInches / this.inchesPerSecond;
    }

    mustGoBack(elapsed, toShootInches, shootToParkInches) {
        return toShootInches / this.inchesPerSecond >= this.untilShooting(elapsed, shootToParkInches);
    }
}

/** PoseHistory.java. Times are whole nanoseconds held in ordinary numbers. */
export class PoseHistory {
    constructor(keepSeconds) {
        this.keepNanos = Math.trunc(keepSeconds * 1e9);
        this.poses = [];
        this.times = [];
    }

    add(nanos, x, y, headingDegrees) {
        this.times.push(nanos);
        this.poses.push([x, y, headingDegrees]);
        while (nanos - this.times[0] > this.keepNanos) {
            this.times.shift();
            this.poses.shift();
        }
    }

    at(nanos) {
        let beforeTime = 0;
        let before = null;
        for (let i = 0; i < this.times.length; i++) {
            const time = this.times[i];
            const current = this.poses[i];
            if (time === nanos) {
                return [...current];
            }
            if (time > nanos) {
                return before === null ? null
                    : PoseHistory.between(before, current, (nanos - beforeTime) / (time - beforeTime));
            }
            before = current;
            beforeTime = time;
        }
        return null;
    }

    static between(a, b, part) {
        const turn = ieeeRemainder(b[2] - a[2], 360);
        return [a[0] + part * (b[0] - a[0]), a[1] + part * (b[1] - a[1]), a[2] + part * turn];
    }
}

/** BallAssist.java */
export const BallAssist = {
    OTHER_SIDES: [45, -45, 90, -90, 135, -135, 180], // degrees round the ball from the straight approach

    bearing(ball, robotX, robotY, headingDegrees) {
        const direction = toDegrees(Math.atan2(ball.y - robotY, ball.x - robotX));
        return ieeeRemainder(direction - headingDegrees, 360);
    },

    choose(balls, robotX, robotY, headingDegrees, currentId, widestBearing) {
        let nearest = null;
        let nearestDistance = Number.MAX_VALUE;
        for (const ball of balls) {
            if (Math.abs(BallAssist.bearing(ball, robotX, robotY, headingDegrees)) > widestBearing) {
                continue;
            }
            if (ball.id === currentId) {
                return ball;
            }
            const distance = Math.hypot(ball.x - robotX, ball.y - robotY);
            if (distance < nearestDistance) {
                nearest = ball;
                nearestDistance = distance;
            }
        }
        return nearest;
    },

    intakeSpot(ball, robotX, robotY, intakeReach) {
        const direction = Math.atan2(ball.y - robotY, ball.x - robotX);
        return [
            ball.x - intakeReach * Math.cos(direction),
            ball.y - intakeReach * Math.sin(direction),
            toDegrees(direction),
        ];
    },

    otherIntakeSpot(ball, robotX, robotY, intakeReach, canStopAt) {
        const straight = Math.atan2(ball.y - robotY, ball.x - robotX);
        for (const turned of BallAssist.OTHER_SIDES) {
            const direction = straight + toRadians(turned);
            const spot = [
                ball.x - intakeReach * Math.cos(direction),
                ball.y - intakeReach * Math.sin(direction),
                ieeeRemainder(toDegrees(direction), 360),
            ];
            if (canStopAt(spot)) {
                return spot;
            }
        }
        return null;
    },

    turnPower(bearingDegrees, powerPerDegree, most) {
        return Math.max(-most, Math.min(most, -bearingDegrees * powerPerDegree));
    },
};
