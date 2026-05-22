"""
Planner Client - Interfaces with the C++ planner engine.

Provides Python bindings for path planning operations, supporting
both direct library calls and socket-based IPC.
"""

import ctypes
import json
import os
import subprocess
import struct
from dataclasses import dataclass, field, asdict
from typing import List, Optional, Tuple


@dataclass
class Vec3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def distance(self, other: 'Vec3') -> float:
        return ((self.x - other.x) ** 2 + (self.y - other.y) ** 2 + (self.z - other.z) ** 2) ** 0.5


@dataclass
class Waypoint:
    position: Vec3 = field(default_factory=Vec3)
    yaw: float = 0.0
    speed: float = 1.0
    is_waypoint: bool = True
    action: str = "hover"


@dataclass
class Obstacle:
    min: Vec3 = field(default_factory=Vec3)
    max: Vec3 = field(default_factory=Vec3)
    id: str = ""
    type: str = "shelf"


@dataclass
class PlanningResult:
    success: bool = False
    message: str = ""
    waypoints: List[Waypoint] = field(default_factory=list)
    total_distance: float = 0.0
    total_time: float = 0.0
    iterations: int = 0


@dataclass
class BoundingBox:
    min: Vec3 = field(default_factory=Vec3)
    max: Vec3 = field(default_factory=Vec3)


@dataclass
class MultiAgentResult:
    success: bool = False
    message: str = ""
    agent_waypoints: List[List[Waypoint]] = field(default_factory=list)
    agent_names: List[str] = field(default_factory=list)
    makespan: float = 0.0
    cbs_iterations: int = 0
    conflicts_resolved: int = 0


class PlannerClient:
    """Client for interfacing with the C++ path planner engine."""

    def __init__(
        self,
        planner_type: str = "astar",
        resolution: float = 0.1,
        margin: float = 0.15,
        safety_distance: float = 1.5,
        use_subprocess: bool = False,
        planner_binary: Optional[str] = None,
    ):
        self.planner_type = planner_type
        self.resolution = resolution
        self.margin = margin
        self.safety_distance = safety_distance
        self.use_subprocess = use_subprocess
        self.planner_binary = planner_binary
        self._bounds: Optional[BoundingBox] = None
        self._obstacles: List[Obstacle] = []
        self._agent_colors = ["#00d4ff", "#22c55e", "#f97316", "#a855f7", "#ec4899"]

    def set_bounds(self, bounds: BoundingBox) -> None:
        self._bounds = bounds

    def load_obstacles(self, obstacles: List[Obstacle]) -> None:
        self._obstacles = obstacles

    def add_obstacle(self, obstacle: Obstacle) -> None:
        self._obstacles.append(obstacle)

    def plan(
        self,
        start: Vec3,
        goal: Vec3,
        max_iterations: int = 200000,
        heuristic_weight: float = 1.2,
    ) -> PlanningResult:
        if self.use_subprocess and self.planner_binary:
            return self._plan_via_subprocess(
                start, goal, max_iterations, heuristic_weight
            )
        return self._plan_embedded(start, goal, max_iterations, heuristic_weight)

    def generate_inspection_waypoints(
        self,
        start: Vec3,
        inspection_points: List[Vec3],
        hover_time: float = 2.0,
        inspection_speed: float = 0.5,
    ) -> List[Waypoint]:
        all_waypoints: List[Waypoint] = []
        current_start = start

        for point in inspection_points:
            result = self.plan(current_start, point)
            if not result.success:
                continue

            for wp in result.waypoints:
                wp.speed = inspection_speed
                wp.is_waypoint = False
                all_waypoints.append(wp)

            if all_waypoints:
                all_waypoints[-1].is_waypoint = True
                all_waypoints[-1].action = "inspect"
                all_waypoints[-1].speed = 0.0

            current_start = point

        return all_waypoints

    def plan_multi_agent(
        self,
        agent_tasks: List[Tuple[Vec3, Vec3]],
        agent_names: Optional[List[str]] = None,
        max_iterations: int = 1000,
    ) -> MultiAgentResult:

        if agent_names is None:
            agent_names = [f"drone_{i}" for i in range(len(agent_tasks))]

        result = MultiAgentResult(
            success=False,
            message="",
            agent_names=agent_names,
        )

        if len(agent_tasks) < 2:
            for task in agent_tasks:
                single_result = self.plan(task[0], task[1])
                if single_result.success:
                    result.agent_waypoints.append(single_result.waypoints)
                else:
                    result.message = single_result.message
                    return result
            result.success = True
            result.message = "Single agent paths generated"
            result.makespan = max(
                (wp[-1].position.distance(wp[0].position) if len(wp) > 1 else 0)
                for wp in result.agent_waypoints
            ) / 1.5 if result.agent_waypoints else 0
            return result

        import math
        res = max(self.resolution, 1e-6)

        def world_to_grid(pos: Vec3) -> Tuple[int, int, int]:
            return (
                int((pos.x - self._bounds.min.x) / res),
                int((pos.y - self._bounds.min.y) / res),
                int((pos.z - self._bounds.min.z) / res),
            )

        def grid_to_world(cell) -> Vec3:
            return Vec3(
                x=self._bounds.min.x + (cell[0] + 0.5) * res,
                y=self._bounds.min.y + (cell[1] + 0.5) * res,
                z=self._bounds.min.z + (cell[2] + 0.5) * res,
            )

        def is_occupied(cell) -> bool:
            pos = grid_to_world(cell)
            margin = self.margin
            for obs in self._obstacles:
                if (obs.min.x - margin <= pos.x <= obs.max.x + margin and
                    obs.min.y - margin <= pos.y <= obs.max.y + margin and
                    obs.min.z - margin <= pos.z <= obs.max.z + margin):
                    return True
            return False

        def in_bounds(cell) -> bool:
            pos = grid_to_world(cell)
            return (self._bounds.min.x <= pos.x <= self._bounds.max.x and
                    self._bounds.min.y <= pos.y <= self._bounds.max.y and
                    self._bounds.min.z <= pos.z <= self._bounds.max.z)

        def plan_single_with_constraints(start, goal, constraints):
            start_cell = world_to_grid(start)
            goal_cell = world_to_grid(goal)

            if not in_bounds(start_cell) or not in_bounds(goal_cell):
                return None
            if is_occupied(start_cell) or is_occupied(goal_cell):
                return None

            import heapq
            from collections import defaultdict

            def is_constrained(cell, t):
                for c in constraints:
                    if c[0] == t and c[1] == cell:
                        return True
                return False

            State = Tuple[Tuple[int, int, int], int]
            open_set = [(0.0, 0, start_cell, [])]
            g_score = {(start_cell, 0): 0.0}
            best_path = None

            iterations = 0
            max_iter = 50000

            while open_set and iterations < max_iter:
                iterations += 1
                f, t, current, path = heapq.heappop(open_set)

                if current == goal_cell:
                    best_path = path + [current]
                    break

                if g_score.get((current, t), float('inf')) < f:
                    continue

                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for dz in (-1, 0, 1):
                            if dx == 0 and dy == 0 and dz == 0:
                                continue
                            neighbor = (current[0] + dx, current[1] + dy, current[2] + dz)
                            new_t = t + 1

                            if not in_bounds(neighbor) or is_occupied(neighbor):
                                continue
                            if is_constrained(neighbor, new_t):
                                continue

                            step_cost = math.sqrt(dx * dx + dy * dy + dz * dz) * res
                            tentative_g = g_score[(current, t)] + step_cost

                            if tentative_g < g_score.get((neighbor, new_t), float('inf')):
                                g_score[(neighbor, new_t)] = tentative_g
                                h = abs(neighbor[0] - goal_cell[0]) + abs(neighbor[1] - goal_cell[1]) + abs(neighbor[2] - goal_cell[2])
                                heapq.heappush(open_set, (tentative_g + h * res, new_t, neighbor, path + [current]))

                wait_t = t + 1
                if not is_constrained(current, wait_t):
                    step_cost = res
                    tentative_g = g_score[(current, t)] + step_cost
                    if tentative_g < g_score.get((current, wait_t), float('inf')):
                        g_score[(current, wait_t)] = tentative_g
                        h = abs(current[0] - goal_cell[0]) + abs(current[1] - goal_cell[1]) + abs(current[2] - goal_cell[2])
                        heapq.heappush(open_set, (tentative_g + h * res, wait_t, current, path + [current]))

            return best_path

        all_paths = []
        for task in agent_tasks:
            path = plan_single_with_constraints(task[0], task[1], [])
            if path is None:
                result.message = f"Agent {len(all_paths)} could not find initial path"
                return result
            all_paths.append(path)

        safe_cells = self.safety_distance / res
        def check_conflict(path1, path2, t):
            if t >= len(path1) or t >= len(path2):
                return None
            p1 = path1[t]
            p2 = path2[t]
            dist = math.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2 + (p1[2] - p2[2])**2)
            if dist < safe_cells:
                return ('vertex', t, p1, p2)
            if t > 0 and t - 1 < len(path1) and t - 1 < len(path2):
                d1 = math.sqrt((path1[t-1][0] - p2[0])**2 + (path1[t-1][1] - p2[1])**2 + (path1[t-1][2] - p2[2])**2)
                d2 = math.sqrt((p1[0] - path2[t-1][0])**2 + (p1[1] - path2[t-1][1])**2 + (p1[2] - path2[t-1][2])**2)
                if d1 < safe_cells or d2 < safe_cells:
                    return ('edge', t, p1, p2)
            return None

        constraints = [[] for _ in agent_tasks]

        for cbs_iter in range(max_iterations):
            conflict_found = None

            for i in range(len(all_paths)):
                for j in range(i + 1, len(all_paths)):
                    max_t = max(len(all_paths[i]), len(all_paths[j]))
                    for t in range(max_t):
                        conflict = check_conflict(all_paths[i], all_paths[j], t)
                        if conflict:
                            conflict_found = (i, j, conflict)
                            break
                    if conflict_found:
                        break
                if conflict_found:
                    break

            if conflict_found is None:
                break

            result.conflicts_resolved += 1
            agent_i, agent_j, (ctype, t, p1, p2) = conflict_found

            for agent_idx, conflict_cell in [(agent_i, p1), (agent_j, p2)]:
                new_constraints = list(constraints[agent_idx]) + [(t, conflict_cell)]
                new_path = plan_single_with_constraints(
                    agent_tasks[agent_idx][0],
                    agent_tasks[agent_idx][1],
                    new_constraints
                )
                if new_path is not None:
                    all_paths[agent_idx] = new_path
                    constraints[agent_idx] = new_constraints
                    break
            else:
                result.message = f"Could not resolve conflict at iteration {cbs_iter}"
                result.cbs_iterations = cbs_iter
                return result

        result.success = True
        result.message = "Multi-agent paths generated"
        result.cbs_iterations = result.conflicts_resolved

        for i, path in enumerate(all_paths):
            waypoints = []
            for t, cell in enumerate(path):
                pos = grid_to_world(cell)
                wp = Waypoint(position=pos)
                if t < len(path) - 1:
                    next_pos = grid_to_world(path[t + 1])
                    wp.yaw = math.atan2(next_pos.y - pos.y, next_pos.x - pos.x)
                waypoints.append(wp)
            result.agent_waypoints.append(waypoints)

        max_time = 0
        for wps in result.agent_waypoints:
            if wps:
                dist = wps[-1].position.distance(wps[0].position) if len(wps) > 1 else 0
                max_time = max(max_time, dist / 1.5)
        result.makespan = max_time

        return result

    def emergency_return(
        self,
        current_position: Vec3,
        home_position: Vec3,
    ) -> List[Waypoint]:

        result = self.plan(current_position, home_position)
        if result.success:
            for wp in result.waypoints:
                wp.speed = max(wp.speed, 3.0)
                wp.action = "emergency_return"
        return result.waypoints

    def get_agent_color(self, agent_id: int) -> str:
        return self._agent_colors[agent_id % len(self._agent_colors)]

    def generate_shelf_obstacles(
        self,
        warehouse_length: float,
        warehouse_width: float,
        warehouse_height: float,
        num_rows: int,
        num_cols: int,
        shelf_height: float,
        shelf_width: float,
        aisle_width: float,
    ) -> List[Obstacle]:
        shelves: List[Obstacle] = []

        usable_length = warehouse_length - 2 * aisle_width
        usable_width = warehouse_width - 2 * aisle_width

        row_spacing = usable_length / num_rows
        col_spacing = (usable_width - num_cols * shelf_width) / (num_cols + 1)

        for r in range(num_rows):
            for c in range(num_cols):
                shelf = Obstacle(
                    id=f"shelf_{r}_{c}",
                    type="shelf",
                    min=Vec3(
                        x=aisle_width + r * row_spacing,
                        y=aisle_width + c * (shelf_width + col_spacing) + col_spacing,
                        z=0.0,
                    ),
                    max=Vec3(
                        x=aisle_width + r * row_spacing + (row_spacing - aisle_width),
                        y=aisle_width + c * (shelf_width + col_spacing) + col_spacing + shelf_width,
                        z=shelf_height,
                    ),
                )
                shelves.append(shelf)

        return shelves

    def _plan_embedded(
        self,
        start: Vec3,
        goal: Vec3,
        max_iterations: int,
        heuristic_weight: float,
    ) -> PlanningResult:
        try:
            from planner_engine_bindings import (
                PyPathPlanner,
                PyVec3,
                PyObstacle,
                PyBoundingBox,
            )

            planner = PyPathPlanner(self.planner_type, self.resolution, self.margin)

            if self._bounds:
                bounds = PyBoundingBox(
                    PyVec3(self._bounds.min.x, self._bounds.min.y, self._bounds.min.z),
                    PyVec3(self._bounds.max.x, self._bounds.max.y, self._bounds.max.z),
                )
                planner.setBounds(bounds)

            for obs in self._obstacles:
                py_obs = PyObstacle(
                    PyVec3(obs.min.x, obs.min.y, obs.min.z),
                    PyVec3(obs.max.x, obs.max.y, obs.max.z),
                    obs.id,
                    obs.type,
                )
                planner.addObstacle(py_obs)

            planner.setMaxIterations(max_iterations)
            planner.setHeuristicWeight(heuristic_weight)

            result = planner.plan(
                PyVec3(start.x, start.y, start.z),
                PyVec3(goal.x, goal.y, goal.z),
            )

            return self._convert_result(result)

        except ImportError:
            return self._plan_pure_python(
                start, goal, max_iterations, heuristic_weight
            )

    def _plan_pure_python(
        self,
        start: Vec3,
        goal: Vec3,
        max_iterations: int,
        heuristic_weight: float,
    ) -> PlanningResult:
        import heapq
        from collections import defaultdict

        if self._bounds is None:
            return PlanningResult(message="No bounds set")

        res = max(self.resolution, 1e-6)
        margin = self.margin

        def world_to_grid(pos: Vec3) -> Tuple[int, int, int]:
            return (
                int((pos.x - self._bounds.min.x) / res),
                int((pos.y - self._bounds.min.y) / res),
                int((pos.z - self._bounds.min.z) / res),
            )

        def grid_to_world(cell: Tuple[int, int, int]) -> Vec3:
            return Vec3(
                x=self._bounds.min.x + (cell[0] + 0.5) * res,
                y=self._bounds.min.y + (cell[1] + 0.5) * res,
                z=self._bounds.min.z + (cell[2] + 0.5) * res,
            )

        def is_occupied(cell: Tuple[int, int, int]) -> bool:
            pos = grid_to_world(cell)
            for obs in self._obstacles:
                if (
                    obs.min.x - margin <= pos.x <= obs.max.x + margin
                    and obs.min.y - margin <= pos.y <= obs.max.y + margin
                    and obs.min.z - margin <= pos.z <= obs.max.z + margin
                ):
                    return True
            return False

        def in_bounds(cell: Tuple[int, int, int]) -> bool:
            pos = grid_to_world(cell)
            return (
                self._bounds.min.x <= pos.x <= self._bounds.max.x
                and self._bounds.min.y <= pos.y <= self._bounds.max.y
                and self._bounds.min.z <= pos.z <= self._bounds.max.z
            )

        def heuristic(a: Tuple[int, int, int], b: Tuple[int, int, int]) -> float:
            dx = abs(a[0] - b[0])
            dy = abs(a[1] - b[1])
            dz = abs(a[2] - b[2])
            return (dx + dy + dz) * res

        start_cell = world_to_grid(start)
        goal_cell = world_to_grid(goal)

        if not in_bounds(start_cell):
            return PlanningResult(message="Start position out of bounds")
        if not in_bounds(goal_cell):
            return PlanningResult(message="Goal position out of bounds")
        if is_occupied(start_cell):
            return PlanningResult(message="Start position is occupied")
        if is_occupied(goal_cell):
            return PlanningResult(message="Goal position is occupied")

        open_set = [(0.0, start_cell)]
        came_from: dict = {}
        g_score: dict = defaultdict(lambda: float("inf"))
        g_score[start_cell] = 0.0

        iterations = 0
        neighbors_26 = [
            (dx, dy, dz)
            for dx in (-1, 0, 1)
            for dy in (-1, 0, 1)
            for dz in (-1, 0, 1)
            if not (dx == 0 and dy == 0 and dz == 0)
        ]

        while open_set and iterations < max_iterations:
            iterations += 1
            current_f, current = heapq.heappop(open_set)

            if current == goal_cell:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()

                waypoints: List[Waypoint] = []
                total_distance = 0.0
                for i, cell in enumerate(path):
                    pos = grid_to_world(cell)
                    wp = Waypoint(position=pos)
                    if i < len(path) - 1:
                        next_pos = grid_to_world(path[i + 1])
                        import math
                        wp.yaw = math.atan2(
                            next_pos.y - pos.y, next_pos.x - pos.x
                        )
                    if i > 0:
                        total_distance += pos.distance(
                            waypoints[-1].position
                        ) if hasattr(pos, 'distance') else (
                            ((pos.x - waypoints[-1].position.x)**2 +
                             (pos.y - waypoints[-1].position.y)**2 +
                             (pos.z - waypoints[-1].position.z)**2) ** 0.5
                        )
                    waypoints.append(wp)

                return PlanningResult(
                    success=True,
                    message="Path found successfully",
                    waypoints=waypoints,
                    total_distance=total_distance,
                    total_time=total_distance / 1.5,
                    iterations=iterations,
                )

            for dx, dy, dz in neighbors_26:
                neighbor = (current[0] + dx, current[1] + dy, current[2] + dz)
                if not in_bounds(neighbor) or is_occupied(neighbor):
                    continue

                import math
                step_cost = math.sqrt(dx * dx + dy * dy + dz * dz) * res
                tentative_g = g_score[current] + step_cost

                if tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f = tentative_g + heuristic(neighbor, goal_cell) * heuristic_weight
                    heapq.heappush(open_set, (f, neighbor))

        return PlanningResult(message="Max iterations reached or no path found")

    def _plan_via_subprocess(
        self,
        start: Vec3,
        goal: Vec3,
        max_iterations: int,
        heuristic_weight: float,
    ) -> PlanningResult:
        request = {
            "planner_type": self.planner_type,
            "resolution": self.resolution,
            "margin": self.margin,
            "max_iterations": max_iterations,
            "heuristic_weight": heuristic_weight,
            "start": asdict(start),
            "goal": asdict(goal),
            "bounds": asdict(self._bounds) if self._bounds else None,
            "obstacles": [asdict(obs) for obs in self._obstacles],
        }

        try:
            proc = subprocess.run(
                [self.planner_binary, json.dumps(request)],
                capture_output=True,
                text=True,
                timeout=30,
            )
            if proc.returncode == 0:
                result_data = json.loads(proc.stdout)
                return self._result_from_dict(result_data)
            return PlanningResult(message=f"Planner failed: {proc.stderr}")
        except subprocess.TimeoutExpired:
            return PlanningResult(message="Planner timeout")
        except (json.JSONDecodeError, FileNotFoundError) as e:
            return PlanningResult(message=f"Planner error: {str(e)}")

    def _convert_result(self, cpp_result) -> PlanningResult:
        waypoints = []
        for wp in cpp_result.waypoints:
            waypoints.append(
                Waypoint(
                    position=Vec3(
                        x=wp.position.x, y=wp.position.y, z=wp.position.z
                    ),
                    yaw=wp.yaw,
                    speed=wp.speed,
                    is_waypoint=wp.is_waypoint,
                    action=wp.action,
                )
            )
        return PlanningResult(
            success=cpp_result.success,
            message=cpp_result.message,
            waypoints=waypoints,
            total_distance=cpp_result.total_distance,
            total_time=cpp_result.total_time,
            iterations=cpp_result.iterations,
        )

    def _result_from_dict(self, data: dict) -> PlanningResult:
        waypoints = []
        for wp_data in data.get("waypoints", []):
            pos_data = wp_data.get("position", {})
            waypoints.append(
                Waypoint(
                    position=Vec3(
                        x=pos_data.get("x", 0.0),
                        y=pos_data.get("y", 0.0),
                        z=pos_data.get("z", 0.0),
                    ),
                    yaw=wp_data.get("yaw", 0.0),
                    speed=wp_data.get("speed", 1.0),
                    is_waypoint=wp_data.get("is_waypoint", True),
                    action=wp_data.get("action", "hover"),
                )
            )
        return PlanningResult(
            success=data.get("success", False),
            message=data.get("message", ""),
            waypoints=waypoints,
            total_distance=data.get("total_distance", 0.0),
            total_time=data.get("total_time", 0.0),
            iterations=data.get("iterations", 0),
        )
