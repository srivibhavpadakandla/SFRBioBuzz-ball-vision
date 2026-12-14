import assert from 'node:assert/strict';
import {test} from 'node:test';
import {codeConfig, worldSettings} from '../js/config.js';
import {Sim, playAuto} from '../js/sim.js';

const SEEDS = [1, 2, 3, 4, 5, 6, 7, 8];
const play = (options = {}) => SEEDS.map(seed => playAuto({seed, ...options}).result());
// Most tests are about chasing balls, so they turn garden-first off
// The ball-chasing tests: no garden or flower trips first, and a garden that never counts as used up
const SIGHT_FIRST = {...codeConfig(), GARDEN_FIRST: false, USE_FLOWERS: false, SOURCE_BALLS: 0};
const WELL_STOCKED = {...worldSettings(), gardenBalls: 6}; // more than a match starts with, to test two trips
const mean = (rows, pick) => rows.reduce((sum, row) => sum + pick(row), 0) / rows.length;

test('with nothing on the floor it scores the preload, uses the garden and parks', () => {
    for (const alliance of ['RED', 'BLUE']) {
        const result = playAuto({scenario: 'empty', alliance}).result();

        assert.ok(result.scored >= 8, `${alliance} scored ${result.scored}`);
        assert.equal(result.isParked, true, `${alliance} parked`);
        assert.equal(result.holding, 0, 'nothing left in the robot');
        assert.ok(result.counts['garden instead'] >= 1, 'it went to the garden');
        assert.equal(result.overLineSeconds, 0, 'stayed on its own half');
    }
});

test('it picks up balls it sees and never holds more than four', () => {
    for (const alliance of ['RED', 'BLUE']) {
        const rows = play({scenario: 'scattered', alliance, cfg: SIGHT_FIRST});

        assert.ok(mean(rows, row => row.counts['picked up'] ?? 0) >= 1, 'vision pickups happen');
        assert.ok(rows.every(row => row.mostHeld <= 4), 'never more than four');
        assert.ok(rows.every(row => row.isParked), 'always parks');
        assert.ok(rows.every(row => row.finishedAt <= 30.02), 'always ends by 30 seconds');
    }
});

test('the same seed plays the same match twice', () => {
    const first = playAuto({scenario: 'scattered', seed: 5});
    const second = playAuto({scenario: 'scattered', seed: 5});

    assert.deepEqual(second.result(), first.result());
    assert.deepEqual(second.events, first.events);
});

test('blue is red turned round', () => {
    const red = playAuto({scenario: 'group', alliance: 'RED'}).result();
    const blue = playAuto({scenario: 'group', alliance: 'BLUE'}).result();

    assert.ok(Math.abs(red.scored - blue.scored) <= 3, `red ${red.scored}, blue ${blue.scored}`);
});

test('a jammed ball is given up on and the auto still finishes', () => {
    const sim = playAuto({scenario: 'custom', extraBalls: [[30, 80, 0, 0, true]], cfg: SIGHT_FIRST});
    const result = sim.result();

    assert.ok(result.counts.target >= 1, 'it went for the ball');
    assert.equal(result.counts['picked up'] ?? 0, 0, 'it never got it');
    assert.equal(sim.world.balls.some(ball => ball.isStuck), true, 'the ball is still on the floor');
    assert.equal(result.isParked, true);
});

test('a look that found nothing is not repeated from the same spot', () => {
    const result = playAuto({scenario: 'empty', cfg: SIGHT_FIRST, settings: WELL_STOCKED}).result();

    assert.equal(result.scored, 10, 'both garden trips fit');
    assert.equal(result.counts['garden instead'], 2);
});

test('a ball beside the hive wall is only taken when coming from another side is switched on', () => {
    const beside = {scenario: 'custom', extraBalls: [[41, 60]]};
    const off = playAuto({...beside, cfg: {...SIGHT_FIRST, TRY_OTHER_SIDES: false}}).result();
    const on = playAuto({...beside, cfg: {...SIGHT_FIRST, TRY_OTHER_SIDES: true}}).result();

    assert.equal(off.counts['picked up'] ?? 0, 0, 'left alone when off');
    assert.equal(on.counts['picked up'], 1, 'picked up when on');
    assert.equal(on.isParked, true);
});

test('a part load is topped up at the garden only when that switch is on', () => {
    const count = cfg => play({scenario: 'scattered', cfg: {...SIGHT_FIRST, ...cfg}})
        .reduce((sum, row) => sum + (row.counts['garden top-up'] ?? 0), 0);

    assert.ok(count({TOP_UP_ON_LAST_TRIP: true}) >= 1, 'some trip is topped up');
    assert.equal(count({TOP_UP_ON_LAST_TRIP: false}), 0);
});

test('garden first empties the garden before chasing a ball, and chases them once it is dry', () => {
    const cfg = {...codeConfig(), USE_FLOWERS: false, SOURCE_BALLS: 0};
    const full = play({scenario: 'scattered', cfg, settings: WELL_STOCKED});
    const dry = play({scenario: 'scattered', cfg, settings: {...worldSettings(), gardenBalls: 0}});

    assert.ok(full.every(row => row.scored >= 9 && (row.counts['picked up'] ?? 0) === 0), 'a full garden is enough');
    assert.ok(dry.every(row => row.counts['garden dry'] === 1), 'it notices the empty garden once');
    assert.ok(mean(dry, row => row.counts['picked up'] ?? 0) >= 1, 'then it picks balls up by sight');
    assert.ok(dry.every(row => row.isParked));
});

test('from a real match start it scores the preload, the garden and the park flower', () => {
    for (const alliance of ['RED', 'BLUE']) {
        const result = playAuto({scenario: 'empty', alliance}).result();

        assert.equal(result.scored, 12, `${alliance}`);
        assert.equal(result.counts.flower, 1, 'one flower trip');
        assert.equal(result.counts['garden instead'], 1, 'one garden trip: it knows the garden starts with four');
        assert.equal(result.isParked, true);
        assert.equal(result.overLineSeconds, 0, 'stayed on its own half');
    }
});

test('with the flowers switched off it scores the preload and the garden', () => {
    const result = playAuto({scenario: 'empty', cfg: {...codeConfig(), USE_FLOWERS: false}}).result();

    assert.equal(result.scored, 8);
    assert.equal(result.counts.flower, undefined);
    assert.equal(result.isParked, true);
});

test('an empty garden sends it to a flower before it chases balls', () => {
    const rows = play({scenario: 'scattered', settings: {...worldSettings(), gardenBalls: 0}});

    assert.ok(rows.every(row => row.counts.flower >= 1), 'a flower trip every time');
    assert.ok(rows.every(row => row.scored >= 8 && row.isParked), 'preload and a flower load, then parked');
});

test('empty flowers cost a trip but not the parking', () => {
    const result = playAuto({scenario: 'empty', settings: {...worldSettings(), flowerBalls: 0}}).result();

    assert.equal(result.scored, 8);
    assert.equal(result.isParked, true);
});

test('a dead camera falls back to the garden', () => {
    const settings = {...worldSettings(), cameraDiesAt: 0.01};
    const rows = play({scenario: 'scattered', settings});

    assert.ok(rows.every(row => (row.counts['picked up'] ?? 0) === 0), 'nothing picked up by sight');
    assert.ok(rows.every(row => row.counts['garden instead'] >= 1 && row.isParked), 'garden and park');
});

test('a camera tilted differently from what the code thinks hurts pickups', () => {
    const good = play({scenario: 'scattered', cfg: SIGHT_FIRST});
    const tilted = play({scenario: 'scattered', cfg: SIGHT_FIRST, settings: {...worldSettings(), cameraTilt: -26}});

    assert.ok(mean(tilted, row => row.counts['picked up'] ?? 0) < mean(good, row => row.counts['picked up'] ?? 0));
});

test('a trip that ends empty-handed far from the shooting spot does not loop forever', () => {
    const settings = {...worldSettings(), pickupChance: 70};

    const result = playAuto({scenario: 'scattered', seed: 22, alliance: 'BLUE', settings, cfg: SIGHT_FIRST}).result();

    assert.ok(result.finishedAt <= 30.02);
});

test('calibrating finds the real tilt of the camera', () => {
    const sim = new Sim({mode: 'teleop', scenario: 'custom', settings: {...worldSettings(), cameraTilt: -23, cameraYaw: 2}});

    const aim = sim.calibrate();

    assert.ok(Math.abs(aim.pitch - -23) < 0.6, `pitch ${aim.pitch}`);
    assert.ok(Math.abs(aim.yaw - 2) < 0.6, `yaw ${aim.yaw}`);
});

test('in teleop the right trigger drives to a ball and picks it up', () => {
    const sim = new Sim({mode: 'teleop', scenario: 'custom', extraBalls: [[60, 34]]});
    sim.gamepad.rightTrigger = true;

    for (let i = 0; i < 600 && sim.world.holding === 0; i++) {
        sim.step();
    }

    assert.equal(sim.world.holding, 1);
});

test('in teleop the sticks drive the robot and letting go stops it', () => {
    const sim = new Sim({mode: 'teleop', scenario: 'custom', cfg: codeConfig()});
    const start = {...sim.world.robot};
    sim.gamepad.axial = 1;
    for (let i = 0; i < 100; i++) {
        sim.step();
    }
    sim.gamepad.axial = 0;
    for (let i = 0; i < 150; i++) {
        sim.step();
    }

    assert.ok(Math.hypot(sim.world.robot.x - start.x, sim.world.robot.y - start.y) > 20, 'it moved');
    assert.ok(Math.hypot(sim.world.robot.vx, sim.world.robot.vy) < 1, 'it stopped');
});
