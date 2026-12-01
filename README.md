# RRT Path Planning Simulation for a Point Robot

An interactive, high-performance simulation of the **Rapidly-exploring Random Tree (RRT)** algorithm with collision detection, real-time tree expansion, path smoothing (shortcutting), point robot navigation, and a multi-map statistical benchmark suite.

---

## 🚀 Quick Start

### 1. Interactive HTML5 Simulator
Simply open [`index.html`](file:///d:/3_1/Mid/Robotics/RRT_implementation/index.html) in any modern web browser (Chrome, Edge, Firefox, Brave):
- Double-click `index.html`, or
- Right-click `index.html` → **Open with** → your preferred browser.

### 2. Command-Line Benchmark (Python Companion)
To run automated trials and compute statistical metrics across all 5 benchmark maps:
```bash
python rrt_benchmark.py
```

---

## 🎯 Features

1. **Point Robot Navigation**:
   - Interactive point robot with heading direction, halo glow, and trajectory trail.
   - Once RRT discovers a path to the goal, the point robot animates smoothly along the collision-free trajectory.
2. **Interactive Drag-and-Drop**:
   - Click and drag the **Start (S)** or **Goal (G)** directly on the canvas to evaluate custom initial/final configurations.
3. **5 Research-Grade Benchmark Maps**:
   - **Map 1: Cluttered Random Forest**: Mixed circular and rectangular obstacles testing spatial density.
   - **Map 2: Narrow Passage / Slit Walls**: Tests the classic narrow aperture problem in sampling-based planning.
   - **Map 3: Concave U-Traps**: Local minima bug-trap testing escape behavior.
   - **Map 4: Multi-Room Floorplan**: Realistic indoor AGV environment with doorways and corridors.
   - **Map 5: Dense Clutter Field**: High-density obstacle stress test.
   - **Procedural Generator**: Infinite randomized seeds.
4. **Built-in Benchmark Suite**:
   - Runs 5, 10, or 20 randomized trials across all 5 benchmark maps in the background.
   - Measures:
     - **Average Search Time ($ms$)**
     - **Success Rate (%)**
     - **Tree Nodes Explored**
     - **Path Length ($px$)**
     - **Path Efficiency ($\frac{\text{Direct Distance}}{\text{Path Length}}$)**
   - Includes **Export CSV** for research reports and papers.
5. **Path Smoothing (Shortcutting)**:
   - Greedy line-of-sight shortcutting eliminates jagged RRT zig-zags into clean, direct robotic paths.
