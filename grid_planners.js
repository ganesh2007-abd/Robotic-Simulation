/** Grid based BFS, DFS and A* planners sharing RRT's collision model. */
class GridPathPlanner {
  constructor({ width, height, obstacles, start, goal, robotRadius = 6, cellSize = 12 }) {
    Object.assign(this, { width, height, obstacles, start, goal, robotRadius, cellSize });
  }

  pointFree(point) {
    if (point.x < this.robotRadius || point.y < this.robotRadius || point.x > this.width - this.robotRadius || point.y > this.height - this.robotRadius) return false;
    return this.obstacles.every(obs => {
      if (obs.type === 'circle') return Math.hypot(point.x - obs.x, point.y - obs.y) > obs.r + this.robotRadius;
      if (obs.type === 'rect') return point.x < obs.x - this.robotRadius || point.x > obs.x + obs.w + this.robotRadius || point.y < obs.y - this.robotRadius || point.y > obs.y + obs.h + this.robotRadius;
      return true;
    });
  }

  segmentFree(a, b) {
    const steps = Math.ceil(Math.hypot(b.x - a.x, b.y - a.y) / (this.robotRadius * 0.75));
    for (let i = 0; i <= steps; i++) {
      const t = steps ? i / steps : 0;
      if (!this.pointFree({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t })) return false;
    }
    return true;
  }

  solve(algorithm) {
    const started = performance.now();
    const cols = Math.floor(this.width / this.cellSize) + 1;
    const rows = Math.floor(this.height / this.cellSize) + 1;
    const id = (x, y) => y * cols + x;
    const xy = key => ({ x: key % cols, y: Math.floor(key / cols) });
    const point = key => { const p = xy(key); return { x: Math.min(this.width - this.robotRadius, p.x * this.cellSize), y: Math.min(this.height - this.robotRadius, p.y * this.cellSize) }; };
    const nearestFree = target => {
      let best = null, distance = Infinity;
      for (let y = 0; y < rows; y++) for (let x = 0; x < cols; x++) {
        const k = id(x, y), p = point(k), d = (p.x - target.x) ** 2 + (p.y - target.y) ** 2;
        if (d < distance && this.pointFree(p) && this.segmentFree(target, p)) { best = k; distance = d; }
      }
      return best;
    };
    const start = nearestFree(this.start), goal = nearestFree(this.goal);
    if (start === null || goal === null) return { success: false, path: [], expanded: 0, timeMs: performance.now() - started };
    if (start === goal) return { success: true, path: [this.start, this.goal], expanded: 1, timeMs: performance.now() - started };

    const offsets = [[1,0],[-1,0],[0,1],[0,-1],[1,1],[1,-1],[-1,1],[-1,-1]];
    const parents = new Int32Array(cols * rows).fill(-1);
    const costs = new Float64Array(cols * rows).fill(Infinity);
    const visited = new Uint8Array(cols * rows);
    const queue = [start];
    const heap = [];
    const heapPush = item => { heap.push(item); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (heap[p].priority <= item.priority) break; heap[i] = heap[p]; i = p; } heap[i] = item; };
    const heapPop = () => { const first = heap[0], last = heap.pop(); if (heap.length) { let i = 0; while (true) { let c = i * 2 + 1; if (c >= heap.length) break; if (c + 1 < heap.length && heap[c + 1].priority < heap[c].priority) c++; if (heap[c].priority >= last.priority) break; heap[i] = heap[c]; i = c; } heap[i] = last; } return first; };
    if (algorithm === 'astar') { queue.length = 0; heapPush({ key: start, priority: 0 }); }
    let head = 0, expanded = 0, found = false;
    costs[start] = 0;
    while (algorithm === 'bfs' ? head < queue.length : algorithm === 'astar' ? heap.length > 0 : queue.length > 0) {
      let current;
      if (algorithm === 'bfs') current = queue[head++];
      else if (algorithm === 'astar') current = heapPop().key;
      else current = queue.pop();
      if (visited[current]) continue;
      visited[current] = 1;
      expanded++;
      if (current === goal) { found = true; break; }
      const pos = xy(current);
      const neighbors = offsets.map(([dx,dy]) => [pos.x + dx, pos.y + dy]).filter(([x,y]) => x >= 0 && y >= 0 && x < cols && y < rows).map(([x,y]) => id(x,y));
      if (algorithm === 'dfs') neighbors.reverse();
      for (const next of neighbors) {
        if (visited[next]) continue;
        const a = point(current), b = point(next);
        if (!this.segmentFree(a, b)) continue;
        const stepCost = Math.hypot(b.x - a.x, b.y - a.y);
        const candidate = costs[current] + (algorithm === 'bfs' || algorithm === 'dfs' ? 1 : stepCost);
        if (candidate >= costs[next]) continue;
        costs[next] = candidate;
        parents[next] = current;
        if (algorithm === 'astar') {
          const target = point(goal), nextPoint = point(next);
          heapPush({ key: next, priority: costs[next] + Math.hypot(nextPoint.x - target.x, nextPoint.y - target.y) });
        } else queue.push(next);
      }
    }
    if (!found) return { success: false, path: [], expanded, timeMs: performance.now() - started };
    const keys = [];
    for (let k = goal; k !== -1; k = parents[k]) { keys.push(k); if (k === start) break; }
    keys.reverse();
    const path = [this.start, ...keys.map(point), this.goal];
    return { success: true, path, expanded, timeMs: performance.now() - started };
  }
}
