/** Wires the page to the simulation: buttons, keyboard, the live views and the many-matches table. */
import {AUTO_SECONDS, BALL_RADIUS, codeConfig, worldSettings} from './config.js';
import {buildSettings, describeChanges, playMany, summaryRow} from './controls.js';
import {CameraView, FieldView} from './render.js';
import {SCENARIOS, STEP_SECONDS, Sim} from './sim.js';

const MOST_STEPS_PER_FRAME = 1200;
const MANY = 100;
const REMOVE_WITHIN = 3; // inches: a click this close to a ball removes it
const LOG_LINES = 200;
const GOOD_EVENTS = new Set(['picked up', 'finished']);
const BAD_EVENTS = new Set(['missed', 'no path', 'over the centre line', 'touched their ball', 'ran out of time']);

const $ = id => document.getElementById(id);
const state = {
    mode: 'auto', alliance: 'RED', scenario: 'scattered', seed: 1,
    values: {world: worldSettings(), code: codeConfig()},
    placed: [], isPlaying: true, speed: 1, owed: 0, lastFrame: null, logged: 0, aim: null, isBusy: false, stopMany: false,
};
const field = new FieldView($('field'));
const cameraView = new CameraView($('cameraView'));
const keysDown = new Set();
let sim = null;

function restart() {
    sim = new Sim({
        mode: state.mode, alliance: state.alliance, scenario: state.scenario, seed: state.seed,
        settings: {...state.values.world}, cfg: {...state.values.code}, extraBalls: state.placed.map(ball => [...ball]),
    });
    state.owed = 0;
    state.logged = 0;
    $('log').replaceChildren();
    $('scenarioAbout').textContent = `${SCENARIOS[state.scenario].about} Click the field to add a ball; click a ball to remove it.`;
    $('keys').hidden = state.mode !== 'teleop';
    $('timeOf').textContent = state.mode === 'auto' ? `of ${AUTO_SECONDS} s` : 'driver control';
    setPlaying(true);
}

function setPlaying(isPlaying) {
    state.isPlaying = isPlaying;
    state.lastFrame = null;
    $('play').textContent = sim.isOver ? 'Play again' : isPlaying ? 'Pause' : 'Play';
}

function frame(now) {
    if (state.isPlaying && !sim.isOver) {
        const elapsed = state.lastFrame === null ? 0 : Math.min(0.1, (now - state.lastFrame) / 1000);
        state.owed += elapsed * state.speed;
        readKeys();
        for (let steps = 0; state.owed >= STEP_SECONDS && steps < MOST_STEPS_PER_FRAME && !sim.isOver; steps++) {
            sim.step();
            state.owed -= STEP_SECONDS;
        }
        if (sim.isOver) {
            setPlaying(false);
        }
    }
    state.lastFrame = now;
    field.draw(sim);
    cameraView.draw(sim);
    showStatus();
    showLog();
    requestAnimationFrame(frame);
}

function setText(id, text) {
    const element = $(id);
    if (element.textContent !== text) {
        element.textContent = text;
    }
}

function showStatus() {
    const result = sim.result();
    setText('time', sim.time.toFixed(1));
    setText('scored', `${result.scored}`);
    setText('shots', `${result.shots} shot${result.shots === 1 ? '' : 's'}`);
    setText('holding', `${result.holding}`);
    setText('doing', sim.isOver ? `done: ${result.scored} scored` : sim.brain.doing);
    setText('camera', `camera: ${sim.vision.getStatus()}`);
    const isAuto = state.mode === 'auto';
    const checks = [
        [result.overLineSeconds === 0 ? 'Stayed on its own half' : `Over the centre line for ${result.overLineSeconds.toFixed(1)} s`,
            result.overLineSeconds === 0 ? '' : 'bad'],
        [result.theirBallsTouched === 0 ? 'Left their balls alone' : `Touched ${result.theirBallsTouched} of their balls`,
            result.theirBallsTouched === 0 ? '' : 'bad'],
        [`Most held: ${result.mostHeld} of 4`, result.mostHeld > 4 ? 'bad' : ''],
        [result.bumps === 0 ? 'Hit nothing' : `Bumped the hive or a wall ${result.bumps} time${result.bumps === 1 ? '' : 's'}`, result.bumps === 0 ? '' : 'bad'],
    ];
    if (isAuto) {
        checks.push([sim.isOver ? (result.isParked ? 'Parked' : 'Not parked at the end') : 'Parking comes last',
            sim.isOver ? (result.isParked ? '' : 'bad') : 'idle']);
    }
    const list = $('checks');
    checks.forEach(([text, kind], i) => {
        const item = list.children[i] ?? list.appendChild(document.createElement('li'));
        if (item.textContent !== text) {
            item.textContent = text;
        }
        if (item.className !== kind) {
            item.className = kind;
        }
    });
    while (list.children.length > checks.length) {
        list.lastChild.remove();
    }
}

function showLog() {
    const log = $('log');
    if (state.logged === sim.events.length) {
        return;
    }
    for (const entry of sim.events.slice(state.logged)) {
        const line = document.createElement('li');
        line.className = GOOD_EVENTS.has(entry.event) ? 'good' : BAD_EVENTS.has(entry.event) ? 'bad' : '';
        const when = document.createElement('span');
        when.textContent = entry.time.toFixed(1);
        const what = document.createElement('span');
        what.textContent = `${entry.event} `;
        const detail = document.createElement('em');
        detail.textContent = `at ${entry.x.toFixed(0)}, ${entry.y.toFixed(0)}${entry.detail ? ` · ${entry.detail}` : ''}`;
        what.append(detail);
        line.append(when, what);
        log.append(line);
    }
    state.logged = sim.events.length;
    while (log.children.length > LOG_LINES) {
        log.firstChild.remove();
    }
    log.scrollTop = log.scrollHeight;
}

/** Keyboard as a gamepad: only in Drive mode. */
function readKeys() {
    if (state.mode !== 'teleop') {
        return;
    }
    const axis = (plus, minus) => (keysDown.has(plus) ? 1 : 0) - (keysDown.has(minus) ? 1 : 0);
    Object.assign(sim.gamepad, {
        axial: axis('w', 's'), lateral: axis('d', 'a'), yaw: axis('e', 'q'),
        rightBumper: keysDown.has('shift'), rightTrigger: keysDown.has(' '),
        leftTrigger: keysDown.has('f'), fire: keysDown.has('g'),
    });
}

const DRIVE_KEYS = new Set(['w', 'a', 's', 'd', 'q', 'e', 'f', 'g', ' ', 'shift']);
const isTyping = target => target instanceof HTMLElement
    && (target.tagName === 'SELECT' || (target.tagName === 'INPUT' && target.type !== 'checkbox' && target.type !== 'range'));

function onKey(event, isDown) {
    const key = event.key.toLowerCase();
    if (state.mode !== 'teleop' || !DRIVE_KEYS.has(key) || isTyping(event.target) || event.metaKey || event.ctrlKey) {
        return;
    }
    if (isDown) {
        keysDown.add(key);
        if (document.activeElement instanceof HTMLElement && document.activeElement !== document.body) {
            document.activeElement.blur(); // so Space drives to a ball instead of pressing the last button
        }
    } else {
        keysDown.delete(key);
    }
    event.preventDefault();
}

function onFieldClick(event) {
    const spot = field.fieldPoint(event);
    if (spot === null) {
        return;
    }
    const near = ball => Math.hypot(ball[0] - spot[0], ball[1] - spot[1]) < REMOVE_WITHIN;
    const live = sim.world.balls.find(ball => near([ball.x, ball.y]));
    if (live) {
        sim.world.balls = sim.world.balls.filter(ball => ball !== live);
        state.placed = state.placed.filter(ball => !near(ball));
        return;
    }
    const x = Math.max(BALL_RADIUS, Math.min(141.5 - BALL_RADIUS, spot[0]));
    const y = Math.max(BALL_RADIUS, Math.min(141.5 - BALL_RADIUS, spot[1]));
    state.placed = [...state.placed, [x, y]];
    sim.world.addBall(x, y);
}

function pressOne(selector, attribute, value) {
    for (const button of document.querySelectorAll(selector)) {
        button.setAttribute('aria-pressed', String(button.getAttribute(attribute) === value));
    }
}

/** One decimal place, without ever printing -0.0. */
const tidy = value => (Math.abs(value) < 0.05 ? 0 : value).toFixed(1);

function calibrate() {
    const aim = sim.calibrate();
    state.aim = aim;
    $('applyAim').hidden = aim === null;
    const code = state.values.code;
    $('aim').textContent = aim === null
        ? 'The camera couldn’t see a ball 30 in ahead of the robot, so there was nothing to measure.'
        : `With a ball 30 in straight ahead, ${aim.pictures} pictures say the camera is tilted ${tidy(aim.pitch)}° and turned `
            + `${tidy(aim.yaw)}°. The code currently has ${code.CAMERA_PITCH_UP}° and ${code.CAMERA_YAW_LEFT}°.`;
}

function applyAim() {
    if (state.aim === null) {
        return;
    }
    state.values.code.CAMERA_PITCH_UP = Math.round(state.aim.pitch * 2) / 2;
    state.values.code.CAMERA_YAW_LEFT = Math.round(state.aim.yaw * 2) / 2;
    $('applyAim').hidden = true;
    $('aim').textContent = `Typed in: ${state.values.code.CAMERA_PITCH_UP}° tilt, ${state.values.code.CAMERA_YAW_LEFT}° turn.`;
    drawSettings();
    restart();
}

async function runMany() {
    if (state.isBusy) {
        state.stopMany = true;
        return;
    }
    state.isBusy = true;
    state.stopMany = false;
    $('many').textContent = 'Stop';
    const label = `${SCENARIOS[state.scenario].name}, ${state.alliance.toLowerCase()}: ${describeChanges(state.values)}`;
    const options = {
        alliance: state.alliance, scenario: state.scenario,
        settings: {...state.values.world}, cfg: {...state.values.code}, extraBalls: state.placed.map(ball => [...ball]),
    };
    try {
        const rows = await playMany(MANY, options, done => { $('manyProgress').textContent = `${done} of ${MANY}`; }, () => state.stopMany);
        if (rows.length > 0) {
            $('manyTable').tBodies[0].append(summaryRow(label, rows));
        }
        $('manyProgress').textContent = state.stopMany ? `stopped after ${rows.length}` : '';
    } catch (error) {
        $('manyProgress').textContent = `Couldn’t finish: ${error instanceof Error ? error.message : error}`;
    } finally {
        state.isBusy = false;
        $('many').textContent = `Play ${MANY} autos`;
    }
}

function drawSettings() {
    buildSettings($('settings'), state.values, (target, key, value) => {
        state.values[target][key] = value;
        restart();
    });
}

function start() {
    const scenario = $('scenario');
    for (const [value, {name}] of Object.entries(SCENARIOS)) {
        scenario.append(new Option(name, value, false, value === state.scenario));
    }
    scenario.addEventListener('change', () => { state.scenario = scenario.value; restart(); });
    $('seed').addEventListener('change', () => {
        state.seed = Math.max(1, Math.min(9999, Math.round(Number($('seed').value)) || 1));
        $('seed').value = state.seed;
        restart();
    });
    $('speed').addEventListener('change', () => { state.speed = Number($('speed').value); });
    $('play').addEventListener('click', () => (sim.isOver ? restart() : setPlaying(!state.isPlaying)));
    $('restart').addEventListener('click', restart);
    for (const button of document.querySelectorAll('[data-mode]')) {
        button.addEventListener('click', () => {
            state.mode = button.dataset.mode;
            pressOne('[data-mode]', 'data-mode', state.mode);
            keysDown.clear();
            restart();
        });
    }
    for (const button of document.querySelectorAll('[data-alliance]')) {
        button.addEventListener('click', () => {
            state.alliance = button.dataset.alliance;
            pressOne('[data-alliance]', 'data-alliance', state.alliance);
            restart();
        });
    }
    for (const box of document.querySelectorAll('[data-show]')) {
        box.addEventListener('change', () => { field.show[box.dataset.show] = box.checked; });
    }
    $('field').addEventListener('click', onFieldClick);
    $('calibrate').addEventListener('click', calibrate);
    $('applyAim').addEventListener('click', applyAim);
    $('many').addEventListener('click', runMany);
    $('clearMany').addEventListener('click', () => $('manyTable').tBodies[0].replaceChildren());
    $('clearBalls').addEventListener('click', () => { state.placed = []; restart(); });
    $('resetSettings').addEventListener('click', () => {
        state.values = {world: worldSettings(), code: codeConfig()};
        drawSettings();
        restart();
    });
    window.addEventListener('keydown', event => onKey(event, true));
    window.addEventListener('keyup', event => onKey(event, false));
    window.addEventListener('blur', () => keysDown.clear());
    $('many').textContent = `Play ${MANY} autos`;
    drawSettings();
    restart();
    requestAnimationFrame(frame);
}

start();
