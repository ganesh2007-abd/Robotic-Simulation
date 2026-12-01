# Robot Path Planning Simulator — User Guide & Research Documentation

This guide covers the four planners (RRT, BFS, DFS, and A*), map import, comparison exports, and the benchmark environments.

---

## 1. How to Open and Run the Simulation

### Option A: Clone and open the web application (Recommended)
No package installation or build step is required. Install Git, clone the public repository, and open the HTML entry point:

```bash
git clone https://github.com/ganesh2007-abd/Robotic-Simulation.git
cd Robotic-Simulation
```

Double-click `index.html` or open it in a modern browser (Chrome, Edge, Firefox, or Brave). If your browser restricts local file access, serve the folder with `python -m http.server 8000` and visit `http://localhost:8000`.

1. **Choose the planner** from the algorithm dropdown: RRT, BFS, DFS, or A*.
2. **Using the Simulator**:
   - **Start Simulation** runs the selected planner and animates its robot along the collision-free path.
   - **Custom Start/Goal**: Click and drag the green circle marked **`S`** (Start) or the red target marked **`G`** (Goal) to any desired collision-free location on the canvas.
   - **Switch Environments** using the environment dropdown, or import a map using the file picker.
   - **Compare All 4 Algorithms** computes routes for RRT, BFS, DFS, and A*, animates each successful route with a colored robot and legend, then downloads `algorithm-comparison.csv`.
   - **Run Multi-Map Benchmark**: Click **"Run Benchmark (5 Maps)"** at the top right to execute multi-trial statistical runs across all 5 maps. You can download the results using the **"Export CSV"** button.

### Map import formats

JSON maps contain a `start`, `goal`, and `obstacles` array. Rectangle obstacles use `{"type":"rect","x":200,"y":100,"w":80,"h":120}`; circles use `{"type":"circle","x":300,"y":250,"r":35}`. Coordinates use the 960 × 640 canvas. A JSON sample:

```json
{"name":"Sample","start":{"x":80,"y":80},"goal":{"x":880,"y":560},"obstacles":[{"type":"rect","x":300,"y":180,"w":100,"h":220}]}
```

PNG, JPG, and BMP images are resampled into the canvas space. Opaque dark pixels are converted to obstacle cells; the default start (80, 80) and goal (880, 560) must remain clear.

---

### Option B: Automated Python Benchmark Companion
If you need terminal logs, tabular data, or headless testing for a report:

1. Open PowerShell or Command Prompt in the project folder:
   ```powershell
   cd Robotic-Simulation
   ```
2. Run the benchmark script:
   ```powershell
   python rrt_benchmark.py
   ```
3. The script executes 10 randomized trials across all 5 benchmark environments and prints out average search times ($ms$), node counts, path lengths, and path efficiencies.

---

## 2. About the RRT (Rapidly-exploring Random Tree) Algorithm

### 2.1 Overview & Mathematical Motivation
The **Rapidly-exploring Random Tree (RRT)** algorithm, developed by Prof. Steven M. LaValle (1998), is a single-query sampling-based motion planning algorithm designed to search non-convex, high-dimensional configuration spaces ($\mathcal{C}$-space).

In path planning for a point robot:
- $\mathcal{C}$: Configuration space (represented as $\mathbb{R}^2$ bounded by width $W$ and height $H$).
- $\mathcal{C}_{obs}$: Space occupied by circular and rectangular obstacles, dilated by the robot's collision radius $r_{robot}$.
- $\mathcal{C}_{free} = \mathcal{C} \setminus \mathcal{C}_{obs}$: Free space through which the robot can safely move.
- The objective is to compute a continuous collision-free path $\tau: [0, 1] \to \mathcal{C}_{free}$ such that $\tau(0) = q_{start}$ and $\tau(1) = q_{goal}$.

### 2.2 Algorithmic Workflow

```mermaid
flowchart TD
    A([Start: Initialize Tree with q_start]) --> B[Sample random state q_rand in C_space]
    B --> C{Apply Goal Bias?}
    C -- With prob p_goal --> D[Set q_rand = q_goal]
    C -- Otherwise --> E[Uniform random sample in C_space]
    D --> F[Find nearest node q_near in Tree]
    E --> F
    F --> G[Steer from q_near toward q_rand by step delta_q -> q_new]
    G --> H{Is segment q_near to q_new collision-free?}
    H -- No --> B
    H -- Yes --> I[Add q_new to Tree with parent = q_near]
    I --> J{Is dist q_new, q_goal <= tolerance?}
    J -- No --> K{Iterations < Max Iterations?}
    K -- Yes --> B
    K -- No --> L([Termination: Path Not Found])
    J -- Yes --> M{Direct connection to q_goal collision-free?}
    M -- No --> B
    M -- Yes --> N[Connect q_goal to Tree]
    N --> O[Backtrack parent pointers to extract Raw Path]
    O --> P[Apply Greedy Shortcutting Path Smoothing]
    P --> Q([Point Robot Navigates Along Trajectory])
```

### 2.3 Key Algorithmic Mechanics

1. **Voronoi Bias**:
   Unlike pure uniform random walk, RRT biases its growth toward the largest unexplored regions of $\mathcal{C}$-space. The probability that an existing node $q_{near}$ is extended is directly proportional to the volume of its Voronoi cell. This drives rapid exploration away from cluttered areas.

2. **Goal Biasing**:
   With a configurable probability (e.g., $10\%$), the random sample $q_{rand}$ is chosen as the exact goal position $q_{goal}$, accelerating convergence toward the target while maintaining sufficient random exploration to escape obstacles.

3. **Incremental Steering ($\Delta q$)**:
   The new configuration $q_{new}$ is computed along the unit direction vector from $q_{near}$ to $q_{rand}$:
   $$q_{new} = q_{near} + \min(\Delta q, \|q_{rand} - q_{near}\|) \frac{q_{rand} - q_{near}}{\|q_{rand} - q_{near}\|}$$

4. **Continuous Collision Checking**:
   Line segments connecting $(q_{near}, q_{new})$ are discretized into sub-steps $\le 0.75 \times r_{robot}$ to guarantee no obstacle tunneling occurs.

5. **Greedy Path Shortcutting (Smoothing)**:
   Because RRT generates stochastic, jagged zig-zags, the simulator applies iterative line-of-sight shortcutting. Random pairs of non-adjacent waypoints $(q_i, q_j)$ are tested for collision-free straight-line connectivity; if free, the intermediate nodes are eliminated, yielding a much shorter and smoother path for the robot.

---

## 3. BFS, DFS, and A* Grid Planners

The three graph-search planners use an 8-connected grid with 12-pixel spacing. Each candidate edge is checked against the same obstacle model and robot radius used by RRT.

- **Breadth-First Search (BFS)** uses a FIFO queue and finds a path with the fewest grid transitions. Diagonal and straight transitions count as one transition.
- **Depth-First Search (DFS)** uses a stack and explores one branch deeply before backtracking. It is complete on the finite grid, but the route can be much longer than BFS or A*.
- **A*** uses Euclidean edge costs and Euclidean distance to the goal as its heuristic. It returns a shortest path on this discretized grid when a path exists.

The grid representation trades geometric precision for finite graph search. RRT remains a continuous-space sampler; its smoothing checkbox applies to its path only.

## 4. Evaluation Metrics

Across the 5 benchmark maps, the simulator tracks:
- **Search Time ($ms$)**: The computational latency from the first sample until a valid connection to $q_{goal}$ is confirmed.
- **Tree Nodes Explored**: Total number of nodes inserted into the search tree, indicating memory complexity and search effort.
- **Path Length ($px$)**: Cumulative Euclidean distance of the final smoothed trajectory:
  $$\text{Length} = \sum_{i=1}^{m-1} \|q_{i+1} - q_i\|$$
- **Path Efficiency ($\eta$)**: The ratio of the theoretical optimal straight-line Euclidean distance to the actual path length:
  $$\eta = \frac{\|q_{goal} - q_{start}\|}{\text{Path Length}} \in (0, 1]$$
  *(Values closer to $1.0$ indicate near-optimal, direct trajectories).*
- **Success Rate (%)**: Percentage of runs reaching the goal within the maximum iteration threshold ($5000$).

---

## 5. Benchmark Environments & Research References

The 5 test environments in this simulation correspond to canonical benchmarks standardized in robotic motion planning literature:

### Map 1: Cluttered Random Forest (Mixed Circular and Rectangular Obstacles)
- **Description**: Features 20 scattered geometric shapes with varying aspect ratios and clearance channels, testing standard spatial density and rejection sampling.
- **Research Significance**: Used to benchmark average exploration velocity and sample rejection rates under uniform spatial clutter.
- **Academic Citations**:
  - S. Karaman and E. Frazzoli, "Sampling-based algorithms for optimal motion planning," *The International Journal of Robotics Research (IJRR)*, vol. 30, no. 7, pp. 846–894, June 2011.
  - S. M. LaValle, *Planning Algorithms*. Cambridge, U.K.: Cambridge University Press, 2006.

---

### Map 2: Narrow Passage / Slit Walls
- **Description**: Two vertical barrier walls spanning the arena, each containing a narrow aperture slit located at different heights, flanked by buffer obstacles.
- **Research Significance**: Represents the seminal **"Narrow Passage Problem"** in motion planning, where the volume of free space in the chokepoint $\mu(\mathcal{C}_{free}^{passage})$ is very small, challenging uniform random sampling.
- **Academic Citations**:
  - L. E. Kavraki, P. Švestka, J.-C. Latombe, and M. H. Overmars, "Probabilistic roadmaps for path planning in high-dimensional configuration spaces," *IEEE Transactions on Robotics and Automation*, vol. 12, no. 4, pp. 566–580, Aug. 1996.
  - D. Hsu, J.-C. Latombe, and R. Motwani, "Path planning in expansive configuration spaces," *International Journal of Computational Geometry & Applications*, vol. 9, no. 04n05, pp. 495–512, 1999.

---

### Map 3: Concave U-Traps (Local Minima / Bug Trap)
- **Description**: Large U-shaped concave obstacles oriented against the start-to-goal vector, flanked by lateral traps.
- **Research Significance**: Demonstrates RRT's ability to escape local minima traps. Greedy goal-biasing pulls nodes into the interior of the U-cavity; the algorithm must rely on Voronoi expansion to discover the route around the exterior.
- **Academic Citations**:
  - J. J. Kuffner and S. M. LaValle, "RRT-Connect: An efficient approach to single-query path planning," in *Proc. IEEE International Conference on Robotics and Automation (ICRA)*, San Francisco, CA, USA, 2000, vol. 2, pp. 995–1001.
  - O. Khatib, "Real-time obstacle avoidance for manipulators and mobile robots," *The International Journal of Robotics Research*, vol. 5, no. 1, pp. 90–98, Mar. 1986.

---

### Map 4: Partitioned Multi-Room / Building Floorplan
- **Description**: A 6-room building floorplan with distinct doorways, corridors, and interior furniture obstacles.
- **Research Significance**: Mimics real-world Automated Guided Vehicle (AGV) and indoor service robot navigation through compartmentalized structures.
- **Academic Citations**:
  - I. A. Şucan, M. Moll, and L. E. Kavraki, "The Open Motion Planning Library," *IEEE Robotics & Automation Magazine*, vol. 19, no. 4, pp. 72–82, Dec. 2012.
  - R. Philippsen and R. Siegwart, "Smooth and constrained path planning for mobile robots in indoor environments," in *Proc. IEEE International Conference on Robotics and Automation (ICRA)*, Taipei, Taiwan, 2003, vol. 1, pp. 459–464.

---

### Map 5: Dense Cluttered Field (Stress Test)
- **Description**: Over 30 tightly packed geometric obstacles creating a dense maze with multiple alternative channels.
- **Research Significance**: Evaluates algorithm scalability, memory consumption, collision detection overhead, and path efficiency in high-density environments.
- **Academic Citations**:
  - S. Karaman and E. Frazzoli, "Sampling-based algorithms for optimal motion planning," *The International Journal of Robotics Research (IJRR)*, vol. 30, no. 7, pp. 846–894, 2011.

---

## 6. Formal References Section (IEEE Format)

```text
[1] S. M. LaValle, "Rapidly-exploring random trees: A new tool for path planning," Computer Science Dept., Iowa State University, Tech. Rep. TR 98-11, Oct. 1998.

[2] S. M. LaValle and J. J. Kuffner Jr., "Randomized kinodynamic planning," The International Journal of Robotics Research (IJRR), vol. 20, no. 5, pp. 378–400, May 2001.

[3] S. Karaman and E. Frazzoli, "Sampling-based algorithms for optimal motion planning," The International Journal of Robotics Research (IJRR), vol. 30, no. 7, pp. 846–894, June 2011.

[4] S. M. LaValle, Planning Algorithms. Cambridge, U.K.: Cambridge University Press, 2006.

[5] L. E. Kavraki, P. Švestka, J.-C. Latombe, and M. H. Overmars, "Probabilistic roadmaps for path planning in high-dimensional configuration spaces," IEEE Transactions on Robotics and Automation, vol. 12, no. 4, pp. 566–580, Aug. 1996.

[6] D. Hsu, J.-C. Latombe, and R. Motwani, "Path planning in expansive configuration spaces," International Journal of Computational Geometry & Applications, vol. 9, no. 04n05, pp. 495–512, 1999.

[7] J. J. Kuffner and S. M. LaValle, "RRT-Connect: An efficient approach to single-query path planning," in Proc. IEEE International Conference on Robotics and Automation (ICRA), San Francisco, CA, USA, 2000, vol. 2, pp. 995–1001.

[8] I. A. Şucan, M. Moll, and L. E. Kavraki, "The Open Motion Planning Library," IEEE Robotics & Automation Magazine, vol. 19, no. 4, pp. 72–82, Dec. 2012.

[9] R. Philippsen and R. Siegwart, "Smooth and constrained path planning for mobile robots in indoor environments," in Proc. IEEE International Conference on Robotics and Automation (ICRA), Taipei, Taiwan, 2003, vol. 1, pp. 459–464.
```
