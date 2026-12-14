// Checks the JavaScript copies in js/logic.js against answers recorded from the robot's real Java
// classes (golden.jsonl, written by Golden.java). Run with: npm test
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {test} from 'node:test';
import {AutoBudget, BallAssist, BallLocator, BallMap, BallRoute, PoseHistory} from '../js/logic.js';

const RADIUS = 1.4;
const cases = readFileSync(new URL('./golden.jsonl', import.meta.url), 'utf8')
    .trim().split('\n').map(line => JSON.parse(line));
const of = kind => cases.filter(c => c.kind === kind);
const number = value => (Number.isFinite(value) ? value : null);

function same(actual, expected, where) {
    if (Array.isArray(expected)) {
        assert.ok(Array.isArray(actual) && actual.length === expected.length, `${where}: ${JSON.stringify(actual)} vs ${JSON.stringify(expected)}`);
        expected.forEach((value, i) => same(actual[i], value, `${where}[${i}]`));
    } else if (typeof expected === 'number') {
        assert.ok(typeof actual === 'number' && Math.abs(actual - expected) <= 1e-9 * Math.max(1, Math.abs(expected)),
            `${where}: got ${actual}, Java says ${expected}`);
    } else {
        assert.equal(actual, expected, where);
    }
}

test('BallLocator answers what the Java answers', () => {
    assert.ok(of('locator').length >= 100);
    of('locator').forEach((c, i) => {
        const a = c.in;
        const locator = new BallLocator(a[0], a[1], a[2], a[3], a[4]);
        same([
            locator.toRobot(a[5], a[6], RADIUS),
            number(locator.floorDepth(a[5], a[6], RADIUS)),
            locator.toView([a[12], a[13]], RADIUS),
            number(BallLocator.sizeDepth(a[14], RADIUS)),
            BallLocator.solveAim(a[5], a[6], a[0], a[2], a[3], a[7], a[8], RADIUS),
            BallLocator.toField([a[12], a[13]], a[9], a[10], a[11]),
            BallLocator.fromField(a[12], a[13], a[9], a[10], a[11]),
        ], c.out, `locator ${i}`);
    });
});

test('BallMap remembers and forgets the same balls as the Java', () => {
    of('map').forEach((c, i) => {
        const map = new BallMap(5, 3, 4, 12);
        c.in.forEach((op, step) => {
            if (op[0] === 'collected') {
                map.collected(op[1], op[2], 10);
            } else if (op[0] === 'skip') {
                map.skip(map.balls()[0]);
            } else {
                map.update(op[3], op[1], x => x < op[2]);
            }
            same(map.balls().map(ball => [ball.id, ball.x, ball.y]), c.out[step], `map ${i} step ${step}`);
        });
    });
});

test('BallRoute picks the same balls in the same order as the Java', () => {
    of('route').forEach((c, i) => {
        const [ballRows, start, home, carried, secondsLeft] = c.in;
        const factor = new Map(ballRows.map(row => [row[0], row[3]]));
        const straight = BallRoute.straight(start, home);
        const scaled = leg => ball => (factor.get(ball.id) < 0 ? Infinity : factor.get(ball.id) * leg(ball));
        const legs = {fromStart: scaled(straight.fromStart), toHome: scaled(straight.toHome)};
        const balls = ballRows.map(row => ({id: row[0], x: row[1], y: row[2]}));
        const best = new BallRoute(30, 0.7, 4).best(balls, start, legs, carried, 4, secondsLeft);
        same(best.map(ball => ball.id), c.out, `route ${i}`);
    });
});

test('AutoBudget, PoseHistory and BallAssist answer what the Java answers', () => {
    of('budget').forEach((c, i) => {
        const budget = new AutoBudget(30, 4, 2, 30);
        same([budget.untilShooting(c.in[0], c.in[2]), budget.mustGoBack(c.in[0], c.in[1], c.in[2])], c.out, `budget ${i}`);
    });
    of('history').forEach((c, i) => {
        const history = new PoseHistory(2.0);
        c.in[0].forEach(([time, pose]) => history.add(time, pose[0], pose[1], pose[2]));
        same(c.in[1].map(when => history.at(when)), c.out, `history ${i}`);
    });
    of('assist').forEach((c, i) => {
        const [ballRows, a, first] = c.in;
        const balls = ballRows.map(row => ({id: row[0], x: row[1], y: row[2]}));
        const ball = {id: 0, x: first[0], y: first[1]};
        const chosen = BallAssist.choose(balls, a[0], a[1], a[2], a[3], a[4]);
        same([
            chosen === null ? null : chosen.id,
            BallAssist.bearing(ball, a[0], a[1], a[2]),
            BallAssist.intakeSpot(ball, a[0], a[1], 7.6),
            BallAssist.otherIntakeSpot(ball, a[0], a[1], 7.6, spot => spot[0] < ball.x - 3),
            BallAssist.otherIntakeSpot(ball, a[0], a[1], 7.6, () => false),
            BallAssist.turnPower(a[5], 0.015, 0.4),
        ], c.out, `assist ${i}`);
    });
});
