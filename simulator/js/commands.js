/**
 * A small stand-in for the Ivy command library, so the auto can be copied from the Java
 * almost line for line. A command has start(), execute(), done() and end(interrupted).
 */
export function command({start = () => {}, execute = () => {}, done = () => true, end = () => {}} = {}) {
    return {start, execute, done, end};
}

export const instant = action => command({start: action});

export function waitMs(ms, clock) {
    let startedAt = 0;
    return command({start: () => { startedAt = clock(); }, done: () => (clock() - startedAt) * 1000 >= ms});
}

/** Builds the command only when it's about to run. */
export function lazy(supplier) {
    let inner = null;
    return command({
        start: () => { inner = supplier(); inner.start(); },
        execute: () => inner.execute(),
        done: () => inner.done(),
        end: interrupted => inner.end(interrupted),
    });
}

const MOST_STEPS_PER_LOOP = 40; // instant steps share one loop, like on the robot

export function sequential(...steps) {
    let index = 0;
    return command({
        start: () => {
            index = 0;
            if (steps.length > 0) {
                steps[0].start();
            }
        },
        execute: () => {
            for (let guard = 0; index < steps.length && guard < MOST_STEPS_PER_LOOP; guard++) {
                steps[index].execute();
                if (!steps[index].done()) {
                    return;
                }
                steps[index].end(false);
                index++;
                if (index < steps.length) {
                    steps[index].start();
                }
            }
        },
        done: () => index >= steps.length,
        end: interrupted => {
            if (interrupted && index < steps.length) {
                steps[index].end(true);
            }
        },
    });
}

/** Runs the command again every time it finishes. Stop it with until(). */
export function loop(inner) {
    return command({
        start: () => inner.start(),
        execute: () => {
            inner.execute();
            if (inner.done()) {
                inner.end(false);
                inner.start();
            }
        },
        done: () => false,
        end: () => inner.end(true),
    });
}

/** Ends the command early when the condition turns true. */
export function until(inner, condition) {
    return command({
        start: () => inner.start(),
        execute: () => inner.execute(),
        done: () => inner.done() || condition(),
        end: interrupted => inner.end(interrupted || !inner.done()),
    });
}

/** Like the SDK's ElapsedTime, on the simulator's clock. */
export function stopwatch(clock) {
    let startedAt = clock();
    return {reset: () => { startedAt = clock(); }, seconds: () => clock() - startedAt};
}
