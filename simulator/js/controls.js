/** The settings panels and the many-matches table. Everything here is page furniture; no robot logic. */
import {LENSES, codeConfig, worldSettings} from './config.js';
import {playAuto} from './sim.js';

/** target says which object a setting lives in: the pretend world, or the numbers the robot's code is given. */
export const GROUPS = [
    {
        title: 'The camera as it really is',
        note: 'Where the webcam actually sits and how well the model does. Change these to see what a bumped or badly measured camera does.',
        fields: [
            {target: 'world', key: 'lens', label: 'Webcam', choices: Object.entries(LENSES).map(([value, lens]) => [value, lens.name])},
            {target: 'world', key: 'cameraTilt', label: 'Tilt (negative is down)', unit: '°', min: -45, max: 0, step: 0.5},
            {target: 'world', key: 'cameraYaw', label: 'Turned to the left', unit: '°', min: -15, max: 15, step: 0.5},
            {target: 'world', key: 'cameraHeight', label: 'Height off the floor', unit: 'in', min: 3, max: 17, step: 0.5},
            {target: 'world', key: 'cameraForward', label: 'Ahead of the robot’s centre', unit: 'in', min: 0, max: 11, step: 0.5},
            {target: 'world', key: 'modelMs', label: 'Time the model takes per picture', unit: 'ms', min: 30, max: 600, step: 10},
            {target: 'world', key: 'ballsFound', label: 'Balls the model finds', unit: '%', min: 10, max: 100, step: 5},
            {target: 'world', key: 'jitterPixels', label: 'Wobble in where it puts the box', unit: 'px', min: 0, max: 12, step: 0.5},
            {target: 'world', key: 'falsePer100', label: 'False balls per 100 pictures', unit: '', min: 0, max: 40, step: 1},
            {target: 'world', key: 'cameraDiesAt', label: 'Camera unplugs at (0 = never)', unit: 's', min: 0, max: 30, step: 0.5},
        ],
    },
    {
        title: 'What the code is told (BallVisionConfig)',
        note: 'The same numbers you can change on the robot’s dashboard. The first four are where the code thinks the camera is.',
        fields: [
            {target: 'code', key: 'CAMERA_PITCH_UP', label: 'CAMERA_PITCH_UP', unit: '°', min: -45, max: 0, step: 0.5},
            {target: 'code', key: 'CAMERA_YAW_LEFT', label: 'CAMERA_YAW_LEFT', unit: '°', min: -15, max: 15, step: 0.5},
            {target: 'code', key: 'CAMERA_HEIGHT', label: 'CAMERA_HEIGHT', unit: 'in', min: 3, max: 17, step: 0.5},
            {target: 'code', key: 'CAMERA_FORWARD', label: 'CAMERA_FORWARD', unit: 'in', min: 0, max: 11, step: 0.5},
            {target: 'code', key: 'LOOK_SECONDS', label: 'LOOK_SECONDS', unit: 's', min: 0.2, max: 1.5, step: 0.1},
            {target: 'code', key: 'PICTURES_TO_CONFIRM', label: 'PICTURES_TO_CONFIRM', unit: '', min: 1, max: 6, step: 1},
            {target: 'code', key: 'MAX_RANGE', label: 'MAX_RANGE', unit: 'in', min: 24, max: 120, step: 4},
            {target: 'code', key: 'CENTER_LINE_MARGIN', label: 'CENTER_LINE_MARGIN', unit: 'in', min: 0, max: 30, step: 1},
            {target: 'code', key: 'DRIVE_SPEED', label: 'DRIVE_SPEED (for time planning)', unit: 'in/s', min: 10, max: 70, step: 5},
            {target: 'code', key: 'PICKUP_WAIT_SECONDS', label: 'PICKUP_WAIT_SECONDS', unit: 's', min: 0.1, max: 2, step: 0.1},
            {target: 'code', key: 'LOOK_WHILE_DRIVING', label: 'LOOK_WHILE_DRIVING', isSwitch: true},
            {target: 'code', key: 'PLAN_AROUND_OBSTACLES', label: 'PLAN_AROUND_OBSTACLES', isSwitch: true},
            {target: 'code', key: 'GARDEN_FIRST', label: 'GARDEN_FIRST', isSwitch: true},
            {target: 'code', key: 'USE_FLOWERS', label: 'USE_FLOWERS', isSwitch: true},
            {target: 'code', key: 'TOP_UP_ON_LAST_TRIP', label: 'TOP_UP_ON_LAST_TRIP', isSwitch: true},
            {target: 'code', key: 'TRY_OTHER_SIDES', label: 'TRY_OTHER_SIDES', isSwitch: true},
        ],
    },
    {
        title: 'The robot and the field',
        note: 'Top speeds are your tuned Pedro constants. The rest are guesses about hardware nobody has measured yet.',
        fields: [
            {target: 'world', key: 'forwardSpeed', label: 'Top speed forward', unit: 'in/s', min: 20, max: 90, step: 1},
            {target: 'world', key: 'strafeSpeed', label: 'Top speed sideways', unit: 'in/s', min: 15, max: 80, step: 1},
            {target: 'world', key: 'acceleration', label: 'Acceleration', unit: 'in/s²', min: 20, max: 150, step: 5},
            {target: 'world', key: 'turnSpeed', label: 'Top turning speed', unit: '°/s', min: 60, max: 500, step: 10},
            {target: 'world', key: 'pickupChance', label: 'Intake takes a ball it touches', unit: '%', min: 10, max: 100, step: 5},
            {target: 'world', key: 'shotSeconds', label: 'Time between shots', unit: 's', min: 0.2, max: 2, step: 0.1},
            {target: 'world', key: 'shotAccuracy', label: 'Shots that score', unit: '%', min: 0, max: 100, step: 5},
            {target: 'world', key: 'drift', label: 'Odometry drift per 100 in driven', unit: 'in', min: 0, max: 10, step: 0.5},
            {target: 'world', key: 'gardenBalls', label: 'Balls the garden can give', unit: '', min: 0, max: 20, step: 1},
            {target: 'world', key: 'flowerBalls', label: 'Balls each flower can give', unit: '', min: 0, max: 8, step: 1},
            {target: 'world', key: 'plannerMargin', label: 'Path planner keep-out round the hive', unit: 'in', min: 0, max: 18, step: 1},
            {target: 'world', key: 'fieldCentric', label: 'Field-centric driving (Drive mode)', isSwitch: true},
        ],
    },
];

const FIELDS = GROUPS.flatMap(group => group.fields);
const DEFAULTS = {world: worldSettings(), code: codeConfig()};

/** Builds the settings panels. onChange(target, key, value) is called after every edit. */
export function buildSettings(container, values, onChange) {
    container.replaceChildren();
    for (const group of GROUPS) {
        const details = document.createElement('details');
        details.className = 'group';
        const summary = document.createElement('summary');
        summary.textContent = group.title;
        const note = document.createElement('p');
        note.className = 'note';
        note.textContent = group.note;
        details.append(summary, note);
        for (const field of group.fields) {
            details.append(fieldRow(field, values, onChange));
        }
        container.append(details);
    }
}

function fieldRow(field, values, onChange) {
    const row = document.createElement('label');
    row.className = 'field';
    const name = document.createElement('span');
    name.className = field.target === 'code' ? 'name code' : 'name';
    name.textContent = field.label;
    const current = values[field.target][field.key];
    let input;
    if (field.choices) {
        input = document.createElement('select');
        for (const [value, text] of field.choices) {
            input.append(new Option(text, value, false, value === current));
        }
        input.addEventListener('change', () => onChange(field.target, field.key, input.value));
        row.append(name, input);
        return row;
    }
    input = document.createElement('input');
    if (field.isSwitch) {
        input.type = 'checkbox';
        input.checked = current;
        input.addEventListener('change', () => onChange(field.target, field.key, input.checked));
        row.classList.add('switch');
        row.append(name, input);
        return row;
    }
    input.type = 'range';
    input.min = field.min;
    input.max = field.max;
    input.step = field.step;
    input.value = current;
    const readout = document.createElement('output');
    const show = () => { readout.textContent = `${Number(input.value)}${field.unit ? ` ${field.unit}` : ''}`; };
    input.addEventListener('input', show);
    input.addEventListener('change', () => onChange(field.target, field.key, Number(input.value)));
    show();
    row.append(name, input, readout);
    return row;
}

/** A short list of what differs from the starting numbers, for labelling a batch of matches. */
export function describeChanges(values) {
    const changes = FIELDS
        .filter(field => values[field.target][field.key] !== DEFAULTS[field.target][field.key])
        .map(field => `${field.label.replace(/ \(.*\)$/, '')} ${values[field.target][field.key]}${field.unit ? ` ${field.unit}` : ''}`);
    return changes.length === 0 ? 'starting numbers' : changes.join(', ');
}

const average = (rows, pick) => rows.reduce((sum, row) => sum + pick(row), 0) / rows.length;
const share = (rows, test) => `${Math.round(100 * rows.filter(test).length / rows.length)}%`;

/** Plays matches one after another without drawing them, giving the page a turn every few matches. */
export async function playMany(count, options, onProgress, shouldStop) {
    const rows = [];
    for (let seed = 1; seed <= count && !shouldStop(); seed++) {
        rows.push(playAuto({...options, seed}).result());
        if (seed % 3 === 0) {
            onProgress(seed);
            await new Promise(resolve => setTimeout(resolve));
        }
    }
    return rows;
}

/** One table row summing up a batch. */
export function summaryRow(label, rows) {
    const bySight = average(rows, row => row.counts['picked up'] ?? 0);
    const scored = rows.map(row => row.scored);
    const cells = [
        label,
        `${rows.length}`,
        `${average(rows, row => row.scored).toFixed(1)} (${Math.min(...scored)}–${Math.max(...scored)})`,
        bySight.toFixed(1),
        (average(rows, row => row.pickups) - bySight).toFixed(1),
        average(rows, row => row.counts.missed ?? 0).toFixed(1),
        share(rows, row => row.isParked),
        share(rows, row => row.overLineSeconds > 0),
        share(rows, row => row.theirBallsTouched > 0),
    ];
    const tr = document.createElement('tr');
    cells.forEach((text, i) => {
        const cell = document.createElement(i === 0 ? 'th' : 'td');
        cell.textContent = text;
        if (i === 0) {
            cell.scope = 'row';
        }
        tr.append(cell);
    });
    return tr;
}
