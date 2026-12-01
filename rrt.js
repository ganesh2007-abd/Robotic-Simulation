/**
 * rrt.js
 * Rapidly-exploring Random Tree (RRT) Algorithm Engine with Collision Detection,
 * Step-by-Step Animation hooks, and Greedy Path Shortcutting.
 */

class RRTPlanner {
  constructor(options = {}) {
    this.width = options.width || 960;
    this.height = options.height || 640;
    this.stepSize = options.stepSize || 22;
    this.goalBias = options.goalBias !== undefined ? options.goalBias : 0.10;
    this.maxIterations = options.maxIterations || 5000;
    this.goalTolerance = options.goalTolerance || 24;
    this.robotRadius = options.robotRadius || 6;

    this.start = options.start || { x: 80, y: 80 };
    this.goal = options.goal || { x: 880, y: 560 };
    this.obstacles = options.obstacles || [];

    this.nodes = [];
    this.rawPath = [];
    this.smoothedPath = [];
    this.isFinished = false;
    this.isSuccess = false;
    this.iterations = 0;
    this.startTime = 0;
    this.endTime = 0;

    this.init();
  }

  init() {
    this.nodes = [{
      x: this.start.x,
      y: this.start.y,
      parent: null,
      id: 0
    }];
    this.rawPath = [];
    this.smoothedPath = [];
    this.isFinished = false;
    this.isSuccess = false;
    this.iterations = 0;
    this.startTime = performance.now();
    this.endTime = 0;
  }

  setMap(mapConfig) {
    this.start = { ...mapConfig.start };
    this.goal = { ...mapConfig.goal };
    this.obstacles = mapConfig.obstacles || [];
    this.init();
  }

  setStart(p) {
    this.start = { x: p.x, y: p.y };
    this.init();
  }

  setGoal(p) {
    this.goal = { x: p.x, y: p.y };
    this.init();
  }

  /**
   * Samples a random configuration in C-space.
   * Employs goal-biasing heuristic with probability goalBias.
   */
  sample() {
    if (Math.random() < this.goalBias) {
      return { x: this.goal.x, y: this.goal.y };
    }
    return {
      x: Math.random() * this.width,
      y: Math.random() * this.height
    };
  }

  /**
   * Finds the nearest existing node in the tree to the sample.
   */
  getNearest(sample) {
    let nearest = this.nodes[0];
    let minDistSq = Infinity;

    for (let i = 0; i < this.nodes.length; i++) {
      const node = this.nodes[i];
      const dx = node.x - sample.x;
      const dy = node.y - sample.y;
      const distSq = dx * dx + dy * dy;
      if (distSq < minDistSq) {
        minDistSq = distSq;
        nearest = node;
      }
    }
    return nearest;
  }

  /**
   * Steer function: Extends a step from nearest node toward sample.
   */
  steer(from, to, maxDistance) {
    const dx = to.x - from.x;
    const dy = to.y - from.y;
    const dist = Math.hypot(dx, dy);

    if (dist <= maxDistance) {
      return { x: to.x, y: to.y };
    }

    const ratio = maxDistance / dist;
    return {
      x: from.x + dx * ratio,
      y: from.y + dy * ratio
    };
  }

  /**
   * Collision checking for a single point taking robot radius into account.
   */
  isPointInCollision(p, buffer = this.robotRadius) {
    // Check canvas boundaries
    if (p.x < buffer || p.x > this.width - buffer ||
        p.y < buffer || p.y > this.height - buffer) {
      return true;
    }

    for (let i = 0; i < this.obstacles.length; i++) {
      const obs = this.obstacles[i];
      if (obs.type === 'circle') {
        const dx = p.x - obs.x;
        const dy = p.y - obs.y;
        if (dx * dx + dy * dy <= (obs.r + buffer) * (obs.r + buffer)) {
          return true;
        }
      } else if (obs.type === 'rect') {
        if (p.x >= obs.x - buffer && p.x <= obs.x + obs.w + buffer &&
            p.y >= obs.y - buffer && p.y <= obs.y + obs.h + buffer) {
          return true;
        }
      }
    }
    return false;
  }

  /**
   * Checks if a straight-line motion between p1 and p2 is collision-free.
   * Incremental discretization with step size <= robotRadius / 2 for robust detection.
   */
  isSegmentCollisionFree(p1, p2, buffer = this.robotRadius) {
    const dist = Math.hypot(p2.x - p1.x, p2.y - p1.y);
    if (dist === 0) return !this.isPointInCollision(p1, buffer);

    const step = Math.max(3, buffer * 0.75);
    const steps = Math.ceil(dist / step);

    for (let i = 0; i <= steps; i++) {
      const t = i / steps;
      const x = p1.x + t * (p2.x - p1.x);
      const y = p1.y + t * (p2.y - p1.y);
      if (this.isPointInCollision({ x, y }, buffer)) {
        return false;
      }
    }
    return true;
  }

  /**
   * Executes a single step of RRT.
   * Returns: { status: 'searching' | 'reached' | 'failed', newNode, nearestNode }
   */
  step() {
    if (this.isFinished) {
      return { status: this.isSuccess ? 'reached' : 'failed' };
    }

    this.iterations++;
    if (this.iterations > this.maxIterations) {
      this.isFinished = true;
      this.isSuccess = false;
      this.endTime = performance.now();
      return { status: 'failed', iterations: this.iterations };
    }

    const randPoint = this.sample();
    const nearestNode = this.getNearest(randPoint);
    const newPoint = this.steer(nearestNode, randPoint, this.stepSize);

    // Collision check from nearest to newPoint
    if (this.isSegmentCollisionFree(nearestNode, newPoint)) {
      const newNode = {
        x: newPoint.x,
        y: newPoint.y,
        parent: nearestNode,
        id: this.nodes.length
      };
      this.nodes.push(newNode);

      // Check if goal region reached
      const distToGoal = Math.hypot(newNode.x - this.goal.x, newNode.y - this.goal.y);
      if (distToGoal <= this.goalTolerance) {
        // Check direct connection to exact goal position
        if (this.isSegmentCollisionFree(newNode, this.goal)) {
          const goalNode = {
            x: this.goal.x,
            y: this.goal.y,
            parent: newNode,
            id: this.nodes.length
          };
          this.nodes.push(goalNode);

          this.isFinished = true;
          this.isSuccess = true;
          this.endTime = performance.now();
          this.rawPath = this.extractPath(goalNode);
          this.smoothedPath = this.smoothPath(this.rawPath);
          return {
            status: 'reached',
            newNode: goalNode,
            nearestNode,
            path: this.smoothedPath,
            rawPath: this.rawPath
          };
        }
      }

      return { status: 'searching', newNode, nearestNode };
    }

    return { status: 'collision', sample: randPoint, nearestNode };
  }

  /**
   * Synchronously solves the RRT problem in a tight loop.
   * Used for high-speed benchmark runs and instant solutions.
   */
  solveSync() {
    this.init();
    const startT = performance.now();

    while (this.iterations < this.maxIterations) {
      const res = this.step();
      if (res.status === 'reached' || res.status === 'failed') {
        break;
      }
    }

    this.endTime = performance.now();
    const elapsed = this.endTime - startT;

    return {
      success: this.isSuccess,
      timeMs: elapsed,
      iterations: this.iterations,
      nodesCount: this.nodes.length,
      rawPath: this.rawPath,
      smoothedPath: this.smoothedPath,
      rawPathLength: this.computePathLength(this.rawPath),
      smoothedPathLength: this.computePathLength(this.smoothedPath)
    };
  }

  /**
   * Backtracks from the goal node to the start node to construct the path.
   */
  extractPath(node) {
    const path = [];
    let curr = node;
    while (curr !== null) {
      path.push({ x: curr.x, y: curr.y });
      curr = curr.parent;
    }
    path.reverse();
    return path;
  }

  /**
   * Greedy shortcutting / path pruning:
   * Replaces zig-zag sequences of nodes with direct collision-free line segments.
   */
  smoothPath(rawPath, iterations = 80) {
    if (!rawPath || rawPath.length <= 2) return [...rawPath];

    let path = [...rawPath];
    for (let iter = 0; iter < iterations; iter++) {
      if (path.length <= 2) break;

      const i = Math.floor(Math.random() * (path.length - 2));
      const j = i + 2 + Math.floor(Math.random() * (path.length - i - 2));
      if (j >= path.length) continue;

      const p1 = path[i];
      const p2 = path[j];

      if (this.isSegmentCollisionFree(p1, p2)) {
        // Direct segment between i and j is collision-free: prune intermediate nodes
        path.splice(i + 1, j - i - 1);
      }
    }
    return path;
  }

  /**
   * Computes the cumulative Euclidean length of a polyline path.
   */
  computePathLength(path) {
    if (!path || path.length < 2) return 0;
    let len = 0;
    for (let i = 0; i < path.length - 1; i++) {
      len += Math.hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
    }
    return len;
  }

  /**
   * Computes straight-line Euclidean distance from start to goal.
   */
  getEuclideanDistance() {
    return Math.hypot(this.goal.x - this.start.x, this.goal.y - this.start.y);
  }

  /**
   * Path efficiency metric: Optimal straight-line distance / Actual path length.
   * Scaled to [0, 1] (or 0% - 100%).
   */
  getEfficiency(path) {
    const len = this.computePathLength(path);
    if (len <= 0) return 0;
    const direct = this.getEuclideanDistance();
    return Math.min(1.0, direct / len);
  }
}
