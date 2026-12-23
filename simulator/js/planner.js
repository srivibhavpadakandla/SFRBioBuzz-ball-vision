/**
 * Stands in for the team's Bass path planner, which isn't in the repository. It keeps the robot's
 * centre out of each obstacle grown by its margin, which is how the obstacle list in AutoBase reads.
 * The real planner may treat margins differently.
 */
import {FIELD} from './config.js';

const CELL = 2;
const STEP = 1;
const NEIGHBOURS = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];

/** The obstacle list from AutoBase.initBass for a TRANSVERSAL auto. solid ones also stop the robot and balls. */
export function fieldObstacles(alliance, margin = 12) {
    return [
        {x: 46, y: 50, w: 2.6, h: 41.4, margin, solid: true, name: 'hive wall'},
        {x: 93.9, y: 50, w: 2.6, h: 41.4, margin, solid: true, name: 'hive wall'},
        {x: 43.4, y: 137.7, w: 6.7, h: 3.8, margin, solid: true, name: 'flower'},
        {x: 137.7, y: 91.4, w: 3.8, h: 6.7, margin, solid: true, name: 'flower'},
        {x: 91.15, y: 0, w: 6.65, h: 3.8, margin, solid: true, name: 'flower'},
        {x: 0, y: 43.65, w: 3.8, h: 6.7, margin, solid: true, name: 'flower'},
        {x: 0, y: 0, w: 0, h: FIELD, margin: 6, name: 'wall'},
        {x: 0, y: FIELD, w: FIELD, h: 0, margin: 6, name: 'wall'},
        {x: 0, y: 0, w: FIELD, h: 0, margin: 6, name: 'wall'},
        {x: FIELD, y: 0, w: 0, h: FIELD, margin: 6, name: 'wall'},
        alliance === 'BLUE'
            ? {x: 0, y: 0, w: 60, h: 144, margin: 12, name: 'their half'}
            : {x: 80, y: 0, w: 60, h: 144, margin: 12, name: 'their half'},
    ];
}

const EDGE_SLACK = 0.5; // inches inside a keep-out an end point may be

export class GridPlanner {
    constructor(obstacles) {
        this.obstacles = obstacles;
        this.size = Math.ceil(FIELD / CELL);
        this.blockedCells = new Uint8Array(this.size * this.size);
        for (let row = 0; row < this.size; row++) {
            for (let col = 0; col < this.size; col++) {
                this.blockedCells[row * this.size + col] = this.isBlocked((col + 0.5) * CELL, (row + 0.5) * CELL) ? 1 : 0;
            }
        }
    }

    /** @param slack inches to shrink every keep-out by */
    isBlocked(x, y, slack = 0) {
        if (x < 0 || y < 0 || x > FIELD || y > FIELD) {
            return true;
        }
        return this.obstacles.some(o => x > o.x - o.margin + slack && x < o.x + o.w + o.margin - slack
            && y > o.y - o.margin + slack && y < o.y + o.h + o.margin - slack);
    }

    isClear(from, to) {
        const length = Math.hypot(to[0] - from[0], to[1] - from[1]);
        const steps = Math.max(1, Math.ceil(length / STEP));
        for (let i = 0; i <= steps; i++) {
            const part = i / steps;
            if (this.isBlocked(from[0] + part * (to[0] - from[0]), from[1] + part * (to[1] - from[1]))) {
                return false;
            }
        }
        return true;
    }

    /** @return points from start to end, or [] if the end can't be reached */
    findPath(start, end) {
        if (this.isBlocked(end[0], end[1])) {
            // The team's park flower point is 0.16 in inside the flower's keep-out, and "Full Auto" drives
            // to it, so an end that close to the edge is allowed: to the nearest free cell, then straight in.
            const entry = this.isBlocked(end[0], end[1], EDGE_SLACK) ? null : this.nearestFree(end);
            const way = entry === null ? [] : this.findPath(start, entry);
            return way.length === 0 ? [] : [...way, end];
        }
        if (this.isBlocked(start[0], start[1])) {
            const exit = this.nearestFree(start);
            const rest = exit === null ? [] : this.findPath(exit, end);
            return rest.length === 0 ? [] : [start, ...rest];
        }
        if (this.isClear(start, end)) {
            return [start, end];
        }
        const cells = this.search(this.cellOf(start), this.cellOf(end));
        if (cells === null) {
            return [];
        }
        const points = [start, ...cells.slice(1, -1).map(cell => this.centerOf(cell)), end];
        return this.straighten(points);
    }

    cellOf(point) {
        const clamp = v => Math.max(0, Math.min(this.size - 1, Math.floor(v / CELL)));
        return clamp(point[1]) * this.size + clamp(point[0]);
    }

    centerOf(cell) {
        return [(cell % this.size + 0.5) * CELL, (Math.floor(cell / this.size) + 0.5) * CELL];
    }

    nearestFree(point) {
        let best = null;
        let bestDistance = Infinity;
        for (let cell = 0; cell < this.blockedCells.length; cell++) {
            if (this.blockedCells[cell]) {
                continue;
            }
            const center = this.centerOf(cell);
            const distance = Math.hypot(center[0] - point[0], center[1] - point[1]);
            if (distance < bestDistance) {
                best = center;
                bestDistance = distance;
            }
        }
        return best;
    }

    /** A* over the grid. Returns cell numbers from start to goal, or null. */
    search(startCell, goalCell) {
        const size = this.size;
        const cost = new Float64Array(size * size).fill(Infinity);
        const cameFrom = new Int32Array(size * size).fill(-1);
        const closed = new Uint8Array(size * size);
        const goalCol = goalCell % size;
        const goalRow = Math.floor(goalCell / size);
        const estimate = cell => Math.hypot(cell % size - goalCol, Math.floor(cell / size) - goalRow);
        const open = [[estimate(startCell), startCell]];
        cost[startCell] = 0;
        while (open.length > 0) {
            let lowest = 0;
            for (let i = 1; i < open.length; i++) {
                if (open[i][0] < open[lowest][0]) {
                    lowest = i;
                }
            }
            const [, cell] = open.splice(lowest, 1)[0];
            if (cell === goalCell) {
                const path = [cell];
                while (cameFrom[path[0]] >= 0) {
                    path.unshift(cameFrom[path[0]]);
                }
                return path;
            }
            if (closed[cell]) {
                continue;
            }
            closed[cell] = 1;
            const col = cell % size;
            const row = Math.floor(cell / size);
            for (const [dc, dr] of NEIGHBOURS) {
                const c = col + dc;
                const r = row + dr;
                if (c < 0 || r < 0 || c >= size || r >= size) {
                    continue;
                }
                const next = r * size + c;
                const cutsCorner = dc !== 0 && dr !== 0
                    && (this.blockedCells[row * size + c] || this.blockedCells[r * size + col]);
                if ((this.blockedCells[next] && next !== goalCell && next !== startCell) || closed[next] || cutsCorner) {
                    continue;
                }
                const through = cost[cell] + Math.hypot(dc, dr);
                if (through < cost[next]) {
                    cost[next] = through;
                    cameFrom[next] = cell;
                    open.push([through + estimate(next), next]);
                }
            }
        }
        return null;
    }

    straighten(points) {
        const result = [points[0]];
        let from = 0;
        while (from < points.length - 1) {
            let to = points.length - 1;
            while (to > from + 1 && !this.isClear(points[from], points[to])) {
                to--;
            }
            result.push(points[to]);
            from = to;
        }
        return result;
    }
}

export function pathLength(points) {
    if (points.length < 2) {
        return Infinity;
    }
    let length = 0;
    for (let i = 0; i < points.length - 1; i++) {
        length += Math.hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1]);
    }
    return length;
}
