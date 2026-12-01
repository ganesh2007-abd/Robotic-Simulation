# Robot Path Planning Simulator

An interactive browser simulator for point robot navigation with four planners: Rapidly-exploring Random Tree (RRT), Breadth-First Search (BFS), Depth-First Search (DFS), and A* Search. Compare all four on the same map, animate their routes, and export planning metrics to CSV.

## Quick start

```bash
git clone https://github.com/ganesh2007-abd/Robotic-Simulation.git
cd Robotic-Simulation
```

Open `index.html` in a current browser. The app uses plain HTML, CSS, and JavaScript; it needs no package installation or build step. To run the Python RRT benchmark, install Python 3 and run `python rrt_benchmark.py` from the repository folder.

## Using the simulator

- Pick an environment or import a map, then choose RRT, BFS, DFS, or A* from the algorithm menu.
- Press **Start Simulation** to plan and animate one robot. Drag the start or goal markers to adjust the query.
- Press **Compare All 4 Algorithms · Download CSV** to compute all four routes, animate the robots in distinct colors, show the legend, and download `algorithm-comparison.csv`.
- JSON maps use `{ "name": "Map name", "start": {"x": 80, "y": 80}, "goal": {"x": 880, "y": 560}, "obstacles": [{"type":"rect","x":200,"y":100,"w":80,"h":120}] }`. Circle obstacles use `{ "type":"circle", "x":300, "y":250, "r":35 }`.
- PNG, JPG, and BMP maps are rasterized to the simulation canvas; dark pixels are treated as obstacles. Image maps use the default start and goal, so leave those locations clear.
- **Run Benchmark (5 Maps)** runs the existing multi-trial RRT benchmark suite and exports its own CSV.

## Algorithms

- **RRT** samples the continuous free space and expands a tree toward collision-free states. The step size, goal bias, iteration limit, and optional path shortcutting control this planner.
- **BFS** explores a collision-checked 8-connected grid in breadth-first order.
- **DFS** explores the same grid depth-first. It is useful for comparing search behavior; its route is not guaranteed to be short.
- **A*** uses Euclidean movement costs and a Euclidean distance heuristic on that grid.

All planners use a point robot with a configurable collision radius in a 960 × 640 world. Grid planners discretize the world at 12 px per cell. Search metrics in the comparison CSV are measured separately for each planner; path length is in canvas pixels.

## Files

- `index.html`, `style.css`, `app.js`: browser interface, styling, and simulation controller.
- `rrt.js`: RRT planner and RRT benchmark helpers.
- `grid_planners.js`: BFS, DFS, and A* planners.
- `maps.js`: five built-in benchmark maps and procedural map generator.
- `DOCUMENTATION.md`: extended usage and algorithm notes.
- `rrt_benchmark.py`: command-line RRT benchmark companion.
