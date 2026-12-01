"""
rrt_benchmark.py
Academic evaluation and benchmark script for RRT (Rapidly-exploring Random Tree)
Computes average pathfinding time, path length, and efficiency across 5 obstacle maps.
"""

import math
import random
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple


@dataclass
class Node:
    x: float
    y: float
    parent: Optional['Node'] = None


@dataclass
class CircleObstacle:
    x: float
    y: float
    r: float


@dataclass
class RectObstacle:
    x: float
    y: float
    w: float
    h: float


class RRT:
    def __init__(
        self,
        start: Tuple[float, float],
        goal: Tuple[float, float],
        obstacles: list,
        width: float = 960.0,
        height: float = 640.0,
        step_size: float = 22.0,
        goal_bias: float = 0.10,
        max_iter: int = 5000,
        goal_tol: float = 24.0,
        robot_radius: float = 6.0
    ):
        self.start = Node(start[0], start[1])
        self.goal = Node(goal[0], goal[1])
        self.obstacles = obstacles
        self.width = width
        self.height = height
        self.step_size = step_size
        self.goal_bias = goal_bias
        self.max_iter = max_iter
        self.goal_tol = goal_tol
        self.robot_radius = robot_radius
        self.tree: List[Node] = [self.start]

    def sample(self) -> Tuple[float, float]:
        if random.random() < self.goal_bias:
            return (self.goal.x, self.goal.y)
        return (random.uniform(0, self.width), random.uniform(0, self.height))

    def get_nearest(self, sample_pt: Tuple[float, float]) -> Node:
        best_dist_sq = float('inf')
        nearest = self.tree[0]
        for node in self.tree:
            dist_sq = (node.x - sample_pt[0]) ** 2 + (node.y - sample_pt[1]) ** 2
            if dist_sq < best_dist_sq:
                best_dist_sq = dist_sq
                nearest = node
        return nearest

    def steer(self, from_node: Node, to_pt: Tuple[float, float]) -> Tuple[float, float]:
        dx = to_pt[0] - from_node.x
        dy = to_pt[1] - from_node.y
        dist = math.hypot(dx, dy)
        if dist <= self.step_size:
            return to_pt
        ratio = self.step_size / dist
        return (from_node.x + dx * ratio, from_node.y + dy * ratio)

    def is_point_collision(self, x: float, y: float) -> bool:
        buf = self.robot_radius
        if x < buf or x > self.width - buf or y < buf or y > self.height - buf:
            return True

        for obs in self.obstacles:
            if isinstance(obs, CircleObstacle):
                if (x - obs.x) ** 2 + (y - obs.y) ** 2 <= (obs.r + buf) ** 2:
                    return True
            elif isinstance(obs, RectObstacle):
                if (obs.x - buf <= x <= obs.x + obs.w + buf and
                        obs.y - buf <= y <= obs.y + obs.h + buf):
                    return True
        return False

    def is_segment_collision_free(self, p1: Tuple[float, float], p2: Tuple[float, float]) -> bool:
        dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        if dist == 0:
            return not self.is_point_collision(p1[0], p1[1])

        steps = max(2, int(dist / (self.robot_radius * 0.75)))
        for i in range(steps + 1):
            t = i / steps
            x = p1[0] + t * (p2[0] - p1[0])
            y = p1[1] + t * (p2[1] - p1[1])
            if self.is_point_collision(x, y):
                return False
        return True

    def plan(self) -> Tuple[bool, Optional[List[Tuple[float, float]]], int]:
        for i in range(self.max_iter):
            sample_pt = self.sample()
            nearest = self.get_nearest(sample_pt)
            new_pt = self.steer(nearest, sample_pt)

            if self.is_segment_collision_free((nearest.x, nearest.y), new_pt):
                new_node = Node(new_pt[0], new_pt[1], parent=nearest)
                self.tree.append(new_node)

                dist_to_goal = math.hypot(new_node.x - self.goal.x, new_node.y - self.goal.y)
                if dist_to_goal <= self.goal_tol:
                    if self.is_segment_collision_free((new_node.x, new_node.y), (self.goal.x, self.goal.y)):
                        goal_node = Node(self.goal.x, self.goal.y, parent=new_node)
                        self.tree.append(goal_node)
                        return True, self.extract_path(goal_node), len(self.tree)

        return False, None, len(self.tree)

    def extract_path(self, node: Node) -> List[Tuple[float, float]]:
        path = []
        curr = node
        while curr:
            path.append((curr.x, curr.y))
            curr = curr.parent
        path.reverse()
        return path

    def smooth_path(self, path: List[Tuple[float, float]], iterations: int = 80) -> List[Tuple[float, float]]:
        if not path or len(path) <= 2:
            return path[:]
        smoothed = path[:]
        for _ in range(iterations):
            if len(smoothed) <= 2:
                break
            i = random.randint(0, len(smoothed) - 3)
            j = random.randint(i + 2, len(smoothed) - 1)
            if self.is_segment_collision_free(smoothed[i], smoothed[j]):
                smoothed = smoothed[:i + 1] + smoothed[j:]
        return smoothed


def get_5_benchmark_maps():
    # Map 1: Cluttered Random Forest
    m1_obs = [
        RectObstacle(180, 40, 70, 140), RectObstacle(300, 220, 120, 60), RectObstacle(140, 380, 110, 90),
        RectObstacle(480, 80, 70, 160), RectObstacle(620, 240, 100, 70), RectObstacle(740, 80, 60, 150),
        CircleObstacle(220, 260, 42), CircleObstacle(400, 130, 48), CircleObstacle(570, 170, 38),
        CircleObstacle(550, 360, 46), CircleObstacle(730, 310, 40), CircleObstacle(830, 180, 44)
    ]
    # Map 2: Narrow Corridor / Slit Walls
    m2_obs = [
        RectObstacle(310, 0, 40, 110), RectObstacle(310, 190, 40, 450),
        RectObstacle(610, 0, 40, 460), RectObstacle(610, 540, 40, 100),
        CircleObstacle(180, 220, 50), CircleObstacle(470, 350, 45), CircleObstacle(760, 200, 50)
    ]
    # Map 3: Concave U-Traps (Local Minima)
    m3_obs = [
        RectObstacle(360, 200, 180, 30), RectObstacle(360, 410, 180, 30), RectObstacle(510, 200, 30, 240),
        RectObstacle(660, 100, 30, 220), RectObstacle(660, 100, 140, 30),
        CircleObstacle(220, 160, 45), CircleObstacle(220, 480, 45)
    ]
    # Map 4: Multi-Room Layout
    m4_obs = [
        RectObstacle(0, 310, 200, 20), RectObstacle(280, 310, 340, 20), RectObstacle(700, 310, 260, 20),
        RectObstacle(310, 0, 20, 110), RectObstacle(310, 180, 20, 130), RectObstacle(310, 330, 20, 140),
        CircleObstacle(470, 160, 42), RectObstacle(440, 450, 90, 70), CircleObstacle(780, 430, 40)
    ]
    # Map 5: Dense Clutter Field
    m5_obs = [
        RectObstacle(130, 50, 60, 80), RectObstacle(250, 30, 80, 60), CircleObstacle(410, 70, 35),
        RectObstacle(530, 40, 70, 90), CircleObstacle(680, 65, 38), CircleObstacle(80, 190, 36),
        RectObstacle(190, 170, 80, 60), CircleObstacle(330, 180, 40), RectObstacle(450, 180, 70, 70),
        CircleObstacle(590, 190, 38), RectObstacle(120, 290, 70, 80), CircleObstacle(260, 310, 40),
        RectObstacle(370, 280, 70, 80), CircleObstacle(510, 320, 42), RectObstacle(630, 290, 80, 70)
    ]

    return [
        {"id": 1, "name": "Cluttered Random Forest", "start": (80, 80), "goal": (880, 560), "obstacles": m1_obs},
        {"id": 2, "name": "Narrow Passage / Slit Walls", "start": (70, 320), "goal": (890, 320), "obstacles": m2_obs},
        {"id": 3, "name": "Concave U-Traps (Local Minima)", "start": (90, 320), "goal": (870, 320), "obstacles": m3_obs},
        {"id": 4, "name": "Multi-Room Floorplan", "start": (80, 80), "goal": (880, 560), "obstacles": m4_obs},
        {"id": 5, "name": "Dense Clutter Field", "start": (60, 60), "goal": (900, 580), "obstacles": m5_obs},
    ]


def compute_path_length(path: List[Tuple[float, float]]) -> float:
    if not path or len(path) < 2:
        return 0.0
    return sum(math.hypot(path[i+1][0] - path[i][0], path[i+1][1] - path[i][1]) for i in range(len(path) - 1))


def run_benchmark(trials_per_map: int = 10):
    maps = get_5_benchmark_maps()
    print("=" * 86)
    print(f"  RRT PATH PLANNING BENCHMARK ({trials_per_map} TRIALS PER MAP)")
    print("=" * 86)
    print(f"{'Map Name':<32} | {'Success':<8} | {'Avg Time (ms)':<14} | {'Avg Nodes':<10} | {'Avg Len (px)':<12} | {'Efficiency'}")
    print("-" * 86)

    overall_times = []
    overall_nodes = []
    overall_effs = []
    total_successes = 0

    for m in maps:
        times_ms = []
        nodes_list = []
        lengths = []
        effs = []
        direct_dist = math.hypot(m["goal"][0] - m["start"][0], m["goal"][1] - m["start"][1])
        success_count = 0

        for _ in range(trials_per_map):
            planner = RRT(m["start"], m["goal"], m["obstacles"])
            t0 = time.perf_counter()
            success, raw_path, node_count = planner.plan()
            t1 = time.perf_counter()

            elapsed_ms = (t1 - t0) * 1000.0
            times_ms.append(elapsed_ms)
            nodes_list.append(node_count)

            if success and raw_path:
                success_count += 1
                smoothed = planner.smooth_path(raw_path)
                p_len = compute_path_length(smoothed)
                lengths.append(p_len)
                eff = min(1.0, direct_dist / p_len) if p_len > 0 else 0
                effs.append(eff)

        avg_time = sum(times_ms) / len(times_ms)
        avg_nodes = sum(nodes_list) / len(nodes_list)
        avg_len = sum(lengths) / len(lengths) if lengths else 0.0
        avg_eff = sum(effs) / len(effs) if effs else 0.0
        succ_rate = (success_count / trials_per_map) * 100.0

        overall_times.append(avg_time)
        overall_nodes.append(avg_nodes)
        if effs:
            overall_effs.append(avg_eff)
        total_successes += success_count

        print(f"{m['name']:<32} | {succ_rate:>6.1f}% | {avg_time:>12.2f} ms | {avg_nodes:>10.0f} | {avg_len:>10.1f} px | {avg_eff*100:>8.1f}%")

    total_runs = len(maps) * trials_per_map
    print("=" * 86)
    print(f"Overall Success Rate:    {(total_successes / total_runs) * 100.0:.1f}%")
    print(f"Overall Avg Search Time: {sum(overall_times)/len(overall_times):.2f} ms")
    print(f"Overall Avg Explored:    {sum(overall_nodes)/len(overall_nodes):.0f} nodes")
    print(f"Overall Avg Efficiency:  {(sum(overall_effs)/len(overall_effs))*100.0:.1f}%")
    print("=" * 86)


if __name__ == "__main__":
    run_benchmark(trials_per_map=10)
