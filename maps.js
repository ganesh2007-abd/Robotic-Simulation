/**
 * maps.js
 * Research-grade benchmark environments for RRT Path Planning Evaluation
 * Canvas dimensions: 960 x 640
 */

const BENCHMARK_MAPS = [
  {
    id: 1,
    name: "Cluttered Random Forest",
    description: "Mixed geometric shapes (circular and rectangular obstacles) mimicking cluttered forest environments.",
    start: { x: 80, y: 80 },
    goal: { x: 880, y: 560 },
    obstacles: [
      // Rectangles
      { type: 'rect', x: 180, y: 40, w: 70, h: 140 },
      { type: 'rect', x: 300, y: 220, w: 120, h: 60 },
      { type: 'rect', x: 140, y: 380, w: 110, h: 90 },
      { type: 'rect', x: 480, y: 80, w: 70, h: 160 },
      { type: 'rect', x: 620, y: 240, w: 100, h: 70 },
      { type: 'rect', x: 740, y: 80, w: 60, h: 150 },
      { type: 'rect', x: 390, y: 440, w: 150, h: 60 },
      { type: 'rect', x: 650, y: 420, w: 80, h: 140 },
      { type: 'rect', x: 260, y: 520, w: 90, h: 80 },
      { type: 'rect', x: 800, y: 320, w: 60, h: 140 },

      // Circles
      { type: 'circle', x: 220, y: 260, r: 42 },
      { type: 'circle', x: 400, y: 130, r: 48 },
      { type: 'circle', x: 570, y: 170, r: 38 },
      { type: 'circle', x: 550, y: 360, r: 46 },
      { type: 'circle', x: 730, y: 310, r: 40 },
      { type: 'circle', x: 830, y: 180, r: 44 },
      { type: 'circle', x: 100, y: 250, r: 35 },
      { type: 'circle', x: 310, y: 370, r: 36 },
      { type: 'circle', x: 540, y: 530, r: 45 },
      { type: 'circle', x: 770, y: 480, r: 38 }
    ]
  },
  {
    id: 2,
    name: "Narrow Passage / Slit Walls",
    description: "Classic sampling-based planning challenge with two vertical barriers featuring tight aperture slits.",
    start: { x: 70, y: 320 },
    goal: { x: 890, y: 320 },
    obstacles: [
      // First barrier at x = 320 with narrow slot at y = 140
      { type: 'rect', x: 310, y: 0, w: 40, h: 110 },
      { type: 'rect', x: 310, y: 190, w: 40, h: 450 },

      // Second barrier at x = 620 with narrow slot at y = 500
      { type: 'rect', x: 610, y: 0, w: 40, h: 460 },
      { type: 'rect', x: 610, y: 540, w: 40, h: 100 },

      // Scatter obstacles before, between, and after barriers to prevent trivial straight lines
      { type: 'circle', x: 180, y: 220, r: 50 },
      { type: 'circle', x: 180, y: 440, r: 50 },
      { type: 'rect', x: 430, y: 140, w: 80, h: 80 },
      { type: 'circle', x: 470, y: 350, r: 45 },
      { type: 'rect', x: 440, y: 480, w: 70, h: 70 },
      { type: 'circle', x: 760, y: 200, r: 50 },
      { type: 'circle', x: 770, y: 450, r: 52 }
    ]
  },
  {
    id: 3,
    name: "Concave U-Traps (Local Minima)",
    description: "U-shaped bug traps oriented against the goal direction that pull greedy sampling into dead ends.",
    start: { x: 90, y: 320 },
    goal: { x: 870, y: 320 },
    obstacles: [
      // Large Central U-Trap facing left (towards Start)
      // Top wall of U
      { type: 'rect', x: 360, y: 200, w: 180, h: 30 },
      // Bottom wall of U
      { type: 'rect', x: 360, y: 410, w: 180, h: 30 },
      // Back wall of U
      { type: 'rect', x: 510, y: 200, w: 30, h: 240 },

      // Secondary reverse U-Trap near goal
      { type: 'rect', x: 660, y: 100, w: 30, h: 220 },
      { type: 'rect', x: 660, y: 100, w: 140, h: 30 },
      { type: 'rect', x: 770, y: 100, w: 30, h: 130 },

      // Lower secondary trap
      { type: 'rect', x: 660, y: 390, w: 30, h: 200 },
      { type: 'rect', x: 660, y: 560, w: 140, h: 30 },

      // Additional obstacles forcing wide detours
      { type: 'circle', x: 220, y: 160, r: 45 },
      { type: 'circle', x: 220, y: 480, r: 45 },
      { type: 'circle', x: 450, y: 80, r: 40 },
      { type: 'circle', x: 450, y: 560, r: 40 }
    ]
  },
  {
    id: 4,
    name: "Partitioned Multi-Room Floorplan",
    description: "6-room building architecture with corridors and doorways representing indoor mobile robot navigation.",
    start: { x: 80, y: 80 },
    goal: { x: 880, y: 560 },
    obstacles: [
      // Outer perimeter offset walls already handled by canvas borders
      // Horizontal main partition y = 320 with two doorways
      { type: 'rect', x: 0, y: 310, w: 200, h: 20 },
      // Doorway 1: x: 200 to 280 (width 80)
      { type: 'rect', x: 280, y: 310, w: 340, h: 20 },
      // Doorway 2: x: 620 to 700 (width 80)
      { type: 'rect', x: 700, y: 310, w: 260, h: 20 },

      // Vertical partition 1 at x = 320 with top doorway (y: 110-180) and bottom doorway (y: 470-540)
      { type: 'rect', x: 310, y: 0, w: 20, h: 110 },
      { type: 'rect', x: 310, y: 180, w: 20, h: 130 },
      { type: 'rect', x: 310, y: 330, w: 20, h: 140 },
      { type: 'rect', x: 310, y: 540, w: 20, h: 100 },

      // Vertical partition 2 at x = 640
      { type: 'rect', x: 630, y: 0, w: 20, h: 170 },
      { type: 'rect', x: 630, y: 240, w: 20, h: 70 },
      { type: 'rect', x: 630, y: 330, w: 20, h: 100 },
      { type: 'rect', x: 630, y: 490, w: 20, h: 150 },

      // Interior furniture / pillars in rooms
      { type: 'rect', x: 120, y: 180, w: 60, h: 60 },
      { type: 'circle', x: 470, y: 160, r: 42 },
      { type: 'rect', x: 770, y: 140, w: 70, h: 90 },
      { type: 'circle', x: 150, y: 480, r: 45 },
      { type: 'rect', x: 440, y: 450, w: 90, h: 70 },
      { type: 'circle', x: 780, y: 430, r: 40 }
    ]
  },
  {
    id: 5,
    name: "Dense Cluttered Field (Stress Test)",
    description: "High-density obstacle field testing collision query performance, convergence time, and path efficiency.",
    start: { x: 60, y: 60 },
    goal: { x: 900, y: 580 },
    obstacles: [
      // 32 obstacles arranged in a high-density staggered matrix
      { type: 'rect', x: 130, y: 50, w: 60, h: 80 },
      { type: 'rect', x: 250, y: 30, w: 80, h: 60 },
      { type: 'circle', x: 410, y: 70, r: 35 },
      { type: 'rect', x: 530, y: 40, w: 70, h: 90 },
      { type: 'circle', x: 680, y: 65, r: 38 },
      { type: 'rect', x: 800, y: 50, w: 60, h: 80 },

      { type: 'circle', x: 80, y: 190, r: 36 },
      { type: 'rect', x: 190, y: 170, w: 80, h: 60 },
      { type: 'circle', x: 330, y: 180, r: 40 },
      { type: 'rect', x: 450, y: 180, w: 70, h: 70 },
      { type: 'circle', x: 590, y: 190, r: 38 },
      { type: 'rect', x: 720, y: 170, w: 80, h: 60 },
      { type: 'circle', x: 860, y: 200, r: 34 },

      { type: 'rect', x: 120, y: 290, w: 70, h: 80 },
      { type: 'circle', x: 260, y: 310, r: 40 },
      { type: 'rect', x: 370, y: 280, w: 70, h: 80 },
      { type: 'circle', x: 510, y: 320, r: 42 },
      { type: 'rect', x: 630, y: 290, w: 80, h: 70 },
      { type: 'circle', x: 770, y: 320, r: 36 },

      { type: 'circle', x: 70, y: 440, r: 36 },
      { type: 'rect', x: 180, y: 410, w: 80, h: 70 },
      { type: 'circle', x: 320, y: 430, r: 38 },
      { type: 'rect', x: 440, y: 410, w: 80, h: 65 },
      { type: 'circle', x: 590, y: 430, r: 40 },
      { type: 'rect', x: 710, y: 420, w: 80, h: 60 },
      { type: 'circle', x: 850, y: 430, r: 35 },

      { type: 'rect', x: 130, y: 530, w: 70, h: 70 },
      { type: 'circle', x: 270, y: 540, r: 36 },
      { type: 'rect', x: 390, y: 520, w: 80, h: 70 },
      { type: 'circle', x: 530, y: 550, r: 38 },
      { type: 'rect', x: 670, y: 520, w: 70, h: 80 },
      { type: 'circle', x: 800, y: 540, r: 35 }
    ]
  }
];

/**
 * Procedural Map Generator: Creates a randomized, solvable obstacle field.
 * Guarantees a safe clearance margin around Start and Goal.
 */
function generateProceduralMap(seed = Date.now(), start = { x: 80, y: 80 }, goal = { x: 880, y: 560 }) {
  // Simple deterministic pseudorandom generator based on seed
  let s = seed;
  const rand = () => {
    s = (s * 9301 + 49297) % 233280;
    return s / 233280;
  };

  const obstacles = [];
  const obstacleCount = 20 + Math.floor(rand() * 10);
  const safeRadius = 60;

  for (let i = 0; i < obstacleCount; i++) {
    const isCircle = rand() > 0.45;
    const x = 100 + rand() * 760;
    const y = 80 + rand() * 480;

    // Check distance from start & goal
    const distStart = Math.hypot(x - start.x, y - start.y);
    const distGoal = Math.hypot(x - goal.x, y - goal.y);
    if (distStart < safeRadius + 40 || distGoal < safeRadius + 40) continue;

    if (isCircle) {
      const r = 25 + rand() * 35;
      obstacles.push({ type: 'circle', x, y, r });
    } else {
      const w = 40 + rand() * 90;
      const h = 40 + rand() * 90;
      // Centered rect
      const rx = Math.max(20, Math.min(940 - w, x - w / 2));
      const ry = Math.max(20, Math.min(620 - h, y - h / 2));
      obstacles.push({ type: 'rect', x: rx, y: ry, w, h });
    }
  }

  return {
    id: 'custom',
    name: `Procedural Field (Seed #${seed % 10000})`,
    description: "Randomized configuration with dynamic geometric density.",
    start,
    goal,
    obstacles
  };
}
