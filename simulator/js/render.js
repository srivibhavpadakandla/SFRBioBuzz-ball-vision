/** Draws the field and the camera's picture. The field is drawn as the physical thing, so it looks the same in light and dark. */
import {BALL_RADIUS, CENTER, FIELD, ROBOT} from './config.js';
import {BallLocator, toRadians} from './logic.js';

const TILE = FIELD / 6;
const INK = {
    floor: '#3b3f45', seam: '#2c2f34', wall: '#15171a', centre: 'rgba(255,255,255,0.45)',
    red: 'rgba(222,72,60,0.10)', blue: 'rgba(64,128,230,0.10)',
    hive: '#d9a520', hiveFill: 'rgba(217,165,32,0.10)', flower: '#d2579c',
    keepOut: 'rgba(255,255,255,0.055)', keepOutLine: 'rgba(255,255,255,0.22)',
    ball: '#f3c62f', ballRim: '#8d6d08', stuck: '#1c1d1f',
    path: '#5fd4e6', known: '#ffffff', target: '#ff8a3c', view: 'rgba(95,212,230,0.16)', viewOff: 'rgba(255,255,255,0.05)',
    viewLine: 'rgba(95,212,230,0.7)', label: 'rgba(255,255,255,0.78)', body: '#22262b', garden: '#63c174',
    good: '#4fd17a', bad: '#ff6b5e', ghost: 'rgba(255,255,255,0.55)',
};
const FONT = '600 11px ui-sans-serif, system-ui, sans-serif';

/** Sizes a canvas for sharp drawing and returns its context scaled to CSS pixels. */
function prepare(canvas) {
    const scale = window.devicePixelRatio || 1;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (canvas.width !== Math.round(width * scale) || canvas.height !== Math.round(height * scale)) {
        canvas.width = Math.round(width * scale);
        canvas.height = Math.round(height * scale);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    return {ctx, width, height};
}

export class FieldView {
    constructor(canvas) {
        this.canvas = canvas;
        this.robotImage = new Image();
        this.robotImage.src = ROBOT.image.file;
        this.show = {keepOut: true, view: true, known: true, path: true};
    }

    /** Field inches from a mouse or touch event. */
    fieldPoint(event) {
        const box = this.canvas.getBoundingClientRect();
        const size = Math.min(box.width, box.height);
        const x = (event.clientX - box.left - (box.width - size) / 2) / size * FIELD;
        const y = FIELD - (event.clientY - box.top - (box.height - size) / 2) / size * FIELD;
        return x < 0 || y < 0 || x > FIELD || y > FIELD ? null : [x, y];
    }

    draw(sim) {
        const {ctx, width, height} = prepare(this.canvas);
        const size = Math.min(width, height);
        ctx.clearRect(0, 0, width, height);
        ctx.save();
        ctx.translate((width - size) / 2, (height - size) / 2);
        this.px = size / FIELD; // CSS pixels per inch
        ctx.scale(this.px, -this.px);
        ctx.translate(0, -FIELD);
        this.ctx = ctx;
        this.floor(sim);
        if (this.show.keepOut) {
            this.keepOut(sim);
        }
        this.fixtures(sim);
        this.marks(sim);
        if (this.show.view) {
            this.cameraWedge(sim);
        }
        if (this.show.path) {
            this.path(sim);
        }
        this.balls(sim);
        if (this.show.known) {
            this.knownBalls(sim);
        }
        this.robot(sim);
        ctx.restore();
    }

    line(width) {
        this.ctx.lineWidth = width / this.px;
    }

    /** Text has to be drawn the right way up, so it undoes the flipped y axis first. */
    text(words, x, y, color = INK.label, align = 'center') {
        const ctx = this.ctx;
        ctx.save();
        ctx.translate(x, y);
        ctx.scale(1 / this.px, -1 / this.px);
        ctx.font = FONT;
        ctx.textAlign = align;
        ctx.textBaseline = 'middle';
        ctx.lineWidth = 3;
        ctx.strokeStyle = 'rgba(0,0,0,0.55)';
        ctx.strokeText(words, 0, 0);
        ctx.fillStyle = color;
        ctx.fillText(words, 0, 0);
        ctx.restore();
    }

    floor(sim) {
        const ctx = this.ctx;
        ctx.fillStyle = INK.floor;
        ctx.fillRect(0, 0, FIELD, FIELD);
        ctx.fillStyle = INK.red;
        ctx.fillRect(0, 0, CENTER, FIELD);
        ctx.fillStyle = INK.blue;
        ctx.fillRect(CENTER, 0, CENTER, FIELD);
        ctx.strokeStyle = INK.seam;
        this.line(1);
        ctx.beginPath();
        for (let i = 1; i < 6; i++) {
            ctx.moveTo(i * TILE, 0);
            ctx.lineTo(i * TILE, FIELD);
            ctx.moveTo(0, i * TILE);
            ctx.lineTo(FIELD, i * TILE);
        }
        ctx.stroke();
        ctx.strokeStyle = INK.centre;
        this.line(1.5);
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.moveTo(CENTER, 0);
        ctx.lineTo(CENTER, FIELD);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.strokeStyle = INK.wall;
        this.line(4);
        ctx.strokeRect(0, 0, FIELD, FIELD);
        this.text(sim.alliance === 'RED' ? 'your half' : 'their half', CENTER / 2, FIELD - 5, 'rgba(255,160,150,0.8)');
        this.text(sim.alliance === 'BLUE' ? 'your half' : 'their half', CENTER * 1.5, FIELD - 5, 'rgba(150,190,255,0.8)');
    }

    /** Where the stand-in path planner won't put the robot's centre. */
    keepOut(sim) {
        const ctx = this.ctx;
        ctx.save();
        ctx.beginPath();
        ctx.rect(0, 0, FIELD, FIELD);
        ctx.clip();
        ctx.fillStyle = INK.keepOut;
        ctx.strokeStyle = INK.keepOutLine;
        this.line(1);
        ctx.setLineDash([1.5, 1.5]);
        for (const o of sim.obstacles) {
            ctx.fillRect(o.x - o.margin, o.y - o.margin, o.w + 2 * o.margin, o.h + 2 * o.margin);
            ctx.strokeRect(o.x - o.margin, o.y - o.margin, o.w + 2 * o.margin, o.h + 2 * o.margin);
        }
        ctx.restore();
    }

    fixtures(sim) {
        const ctx = this.ctx;
        const walls = sim.obstacles.filter(o => o.name === 'hive wall');
        if (walls.length === 2) {
            const [a, b] = walls;
            ctx.fillStyle = INK.hiveFill;
            ctx.fillRect(a.x + a.w, a.y, b.x - a.x - a.w, a.h);
            this.text(this.px > 4 ? 'HIVE (robots can drive under)' : 'HIVE', (a.x + b.x + b.w) / 2, a.y + a.h / 2, 'rgba(240,200,90,0.75)');
        }
        for (const o of sim.obstacles.filter(solid => solid.solid)) {
            ctx.fillStyle = o.name === 'flower' ? INK.flower : INK.hive;
            ctx.fillRect(o.x, o.y, o.w, o.h);
        }
    }

    marks(sim) {
        const ctx = this.ctx;
        const spots = [[sim.auto.shootGardenSideInside, 'shoot'], [sim.auto.parkBottom, 'park'], [sim.auto.start, 'start']];
        this.line(1.5);
        for (const [pose, name] of spots) {
            ctx.strokeStyle = INK.label;
            ctx.setLineDash([1.2, 1.2]);
            ctx.beginPath();
            ctx.arc(pose.x, pose.y, 3, 0, 2 * Math.PI);
            ctx.stroke();
            ctx.setLineDash([]);
            this.text(name, pose.x, pose.y - 6);
        }
        for (const source of [sim.world.garden, ...sim.world.flowers]) {
            if (!source.spot) {
                continue;
            }
            ctx.strokeStyle = INK.garden;
            ctx.beginPath();
            ctx.arc(source.spot[0], source.spot[1], 4, 0, 2 * Math.PI);
            ctx.stroke();
            const right = source.spot[0] < CENTER;
            this.text(`${source.name}: ${source.left} left`, source.spot[0] + (right ? 6 : -6), source.spot[1] - 4, INK.garden, right ? 'left' : 'right');
        }
    }

    /** The patch of floor the camera can see, out to the furthest ball the code will believe. */
    cameraWedge(sim) {
        const {camera, world, cfg} = sim;
        const real = camera.real;
        const halfUp = Math.atan(camera.viewUp);
        const halfRight = Math.atan(camera.viewRight);
        const down = -real.pitch;
        if (down + halfUp <= 0) {
            return;
        }
        const near = real.cameraHeight / Math.tan(down + halfUp);
        const far = Math.min(cfg.MAX_RANGE, down - halfUp > 0 ? real.cameraHeight / Math.tan(down - halfUp) : Infinity);
        const lens = BallLocator.toField([real.cameraForward, real.cameraLeft], world.robot.x, world.robot.y, world.robot.heading);
        const aim = toRadians(world.robot.heading) + real.yaw;
        const ctx = this.ctx;
        ctx.beginPath();
        ctx.arc(lens[0], lens[1], far, aim - halfRight, aim + halfRight);
        ctx.arc(lens[0], lens[1], Math.min(near, far), aim + halfRight, aim - halfRight, true);
        ctx.closePath();
        ctx.fillStyle = camera.isEnabled ? INK.view : INK.viewOff;
        ctx.fill();
        if (camera.isEnabled) {
            ctx.strokeStyle = INK.viewLine;
            this.line(1);
            ctx.stroke();
        }
    }

    path(sim) {
        const {world} = sim;
        if (world.mode !== 'follow' || !world.path) {
            return;
        }
        const ctx = this.ctx;
        ctx.strokeStyle = INK.path;
        this.line(2);
        ctx.setLineDash([2, 1.5]);
        ctx.beginPath();
        world.path.points.forEach((point, i) => (i === 0 ? ctx.moveTo(point[0], point[1]) : ctx.lineTo(point[0], point[1])));
        ctx.stroke();
        ctx.setLineDash([]);
    }

    balls(sim) {
        const ctx = this.ctx;
        this.line(1);
        for (const ball of sim.world.balls) {
            ctx.beginPath();
            ctx.arc(ball.x, ball.y, BALL_RADIUS, 0, 2 * Math.PI);
            ctx.fillStyle = INK.ball;
            ctx.fill();
            ctx.strokeStyle = INK.ballRim;
            ctx.stroke();
            if (ball.isStuck) {
                ctx.strokeStyle = INK.stuck;
                ctx.beginPath();
                ctx.moveTo(ball.x - 0.8, ball.y - 0.8);
                ctx.lineTo(ball.x + 0.8, ball.y + 0.8);
                ctx.moveTo(ball.x - 0.8, ball.y + 0.8);
                ctx.lineTo(ball.x + 0.8, ball.y - 0.8);
                ctx.stroke();
            }
        }
    }

    /** What the robot's code believes: a ring per ball it has on its map, and a cross-hair on its target. */
    knownBalls(sim) {
        const ctx = this.ctx;
        const map = sim.vision.map;
        this.line(1.5);
        for (const track of map.tracks) {
            const isConfirmed = track.hits >= map.hitsToConfirm;
            ctx.strokeStyle = map.isSkipped(track.ball) ? INK.bad : INK.known;
            ctx.setLineDash(isConfirmed ? [] : [1, 1]);
            ctx.beginPath();
            ctx.arc(track.ball.x, track.ball.y, 3.2, 0, 2 * Math.PI);
            ctx.stroke();
        }
        ctx.setLineDash([]);
        const target = sim.brain.target ?? sim.brain.pickupGoal;
        if (target) {
            ctx.strokeStyle = INK.target;
            this.line(2);
            ctx.beginPath();
            ctx.arc(target.x, target.y, 4.6, 0, 2 * Math.PI);
            for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
                ctx.moveTo(target.x + dx * 3.4, target.y + dy * 3.4);
                ctx.lineTo(target.x + dx * 6.6, target.y + dy * 6.6);
            }
            ctx.stroke();
        }
    }

    robot(sim) {
        const ctx = this.ctx;
        const {world} = sim;
        const {robot} = world;
        const image = ROBOT.image;
        ctx.save();
        ctx.translate(robot.x, robot.y);
        ctx.rotate(toRadians(robot.heading)); // now +x is the robot's forward, +y its left
        ctx.fillStyle = INK.body;
        ctx.fillRect(ROBOT.rear, ROBOT.right, ROBOT.front - ROBOT.rear, ROBOT.left - ROBOT.right);
        if (this.robotImage.complete && this.robotImage.naturalWidth > 0) {
            ctx.save();
            ctx.rotate(-Math.PI / 2); // the picture has forward pointing up
            ctx.scale(1 / image.pixelsPerInch, -1 / image.pixelsPerInch);
            ctx.drawImage(this.robotImage, -image.centerX, -image.centerY);
            ctx.restore();
        }
        ctx.strokeStyle = world.intakeOn ? INK.good : 'rgba(255,255,255,0.35)';
        this.line(world.intakeOn ? 3 : 1.5);
        ctx.beginPath();
        ctx.moveTo(ROBOT.front, -ROBOT.intakeHalfWidth);
        ctx.lineTo(ROBOT.front, ROBOT.intakeHalfWidth);
        ctx.stroke();
        for (let i = 0; i < world.holding; i++) {
            ctx.beginPath();
            ctx.arc(-1.5, (i - (world.holding - 1) / 2) * 3.2, BALL_RADIUS, 0, 2 * Math.PI);
            ctx.fillStyle = INK.ball;
            ctx.fill();
            ctx.strokeStyle = INK.ballRim;
            this.line(1);
            ctx.stroke();
        }
        ctx.restore();
        const believed = world.believedPose();
        if (Math.hypot(believed.x - robot.x, believed.y - robot.y) > 0.5) {
            ctx.save();
            ctx.translate(believed.x, believed.y);
            ctx.rotate(believed.heading);
            ctx.strokeStyle = INK.ghost;
            this.line(1.5);
            ctx.setLineDash([1.5, 1.5]);
            ctx.strokeRect(ROBOT.rear, ROBOT.right, ROBOT.front - ROBOT.rear, ROBOT.left - ROBOT.right);
            ctx.restore();
            this.text('where it thinks it is', believed.x, believed.y - 12, INK.ghost);
        }
    }
}

/** The camera's picture: the floor, the balls really in view, and a box for each thing the model reported. */
export class CameraView {
    constructor(canvas) {
        this.canvas = canvas;
    }

    draw(sim) {
        const {ctx, width, height} = prepare(this.canvas);
        const {camera, world, vision} = sim;
        const toPixel = view => [width / 2 + view[0] / camera.viewRight * width / 2, height / 2 - view[1] / camera.viewUp * height / 2];
        const fromRobot = (x, y) => BallLocator.fromField(x, y, world.robot.x, world.robot.y, world.robot.heading);
        ctx.fillStyle = '#4a4e55';
        ctx.fillRect(0, 0, width, height);
        ctx.save();
        ctx.beginPath();
        ctx.rect(0, 0, width, height);
        ctx.clip();
        ctx.strokeStyle = 'rgba(0,0,0,0.35)';
        ctx.lineWidth = 1;
        for (let i = 0; i <= 6; i++) {
            for (const along of [true, false]) {
                ctx.beginPath();
                let wasVisible = false;
                for (let s = 0; s <= FIELD; s += 3) {
                    const view = camera.real.toView(along ? fromRobot(i * TILE, s) : fromRobot(s, i * TILE), 0);
                    const isVisible = view !== null && Math.abs(view[0]) < 3 * camera.viewRight && Math.abs(view[1]) < 3 * camera.viewUp;
                    if (isVisible) {
                        const [px, py] = toPixel(view);
                        if (wasVisible) {
                            ctx.lineTo(px, py);
                        } else {
                            ctx.moveTo(px, py);
                        }
                    }
                    wasVisible = isVisible;
                }
                ctx.stroke();
            }
        }
        for (const ball of world.balls) {
            const view = camera.real.toView(fromRobot(ball.x, ball.y), BALL_RADIUS);
            if (view === null) {
                continue;
            }
            const depth = camera.depthOf(fromRobot(ball.x, ball.y), BALL_RADIUS);
            const [px, py] = toPixel(view);
            ctx.beginPath();
            ctx.arc(px, py, Math.max(1, BALL_RADIUS / depth / camera.viewRight * width / 2), 0, 2 * Math.PI);
            ctx.fillStyle = INK.ball;
            ctx.fill();
        }
        ctx.font = FONT;
        ctx.textBaseline = 'bottom';
        for (const {ball, verdict} of camera.isEnabled ? vision.judged : []) {
            const [px, py] = toPixel([ball.right, ball.up]);
            const half = Math.max(4, ball.size / camera.viewRight * width / 4);
            ctx.strokeStyle = verdict === 'used' ? INK.good : INK.bad;
            ctx.lineWidth = 2;
            ctx.strokeRect(px - half, py - half, 2 * half, 2 * half);
            ctx.fillStyle = ctx.strokeStyle;
            ctx.fillText(verdict === 'used' ? `ball ${ball.confidence.toFixed(2)}` : verdict, px - half, py - half - 2);
        }
        ctx.restore();
        const problem = vision.getProblem();
        if (!camera.isEnabled || problem) {
            ctx.fillStyle = 'rgba(20,22,25,0.62)';
            ctx.fillRect(0, 0, width, height);
            ctx.fillStyle = '#fff';
            ctx.font = '600 13px ui-sans-serif, system-ui, sans-serif';
            ctx.textAlign = 'center';
            ctx.textBaseline = 'middle';
            ctx.fillText(problem ?? 'camera paused (the robot only looks when it needs to)', width / 2, height / 2);
            ctx.textAlign = 'left';
        }
    }
}
