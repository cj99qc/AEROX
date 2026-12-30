"""CPU-only shortest-path baselines for synthetic occupancy grids.

This module provides deterministic four-connected A* and Dijkstra planners and
a precisely named full-replan baseline for changed occupancy. It is a synthetic
2D grid benchmark only: it has no ROS, Isaac Sim, perception, vehicle dynamics,
or safety behavior, and its paths are not flight-ready routes. Reported runtime
is a local wall-clock measurement and can vary between runs and machines.
"""

from __future__ import annotations

from dataclasses import dataclass
from heapq import heappop, heappush
from math import inf
from time import perf_counter
from typing import Literal


Cell = tuple[int, int]
PlannerName = Literal["astar", "dijkstra"]


@dataclass(frozen=True)
class OccupancyGrid:
    """Finite, immutable grid; ``(0, 0)`` is the lower-left cell."""

    width: int
    height: int
    blocked: frozenset[Cell] = frozenset()

    def __post_init__(self) -> None:
        if type(self.width) is not int or self.width <= 0:
            raise ValueError("width must be a positive integer")
        if type(self.height) is not int or self.height <= 0:
            raise ValueError("height must be a positive integer")
        try:
            blocked = frozenset(self.blocked)
        except TypeError as exc:
            raise ValueError("blocked must be an iterable of cells") from exc
        for cell in blocked:
            _validate_cell(cell, self.width, self.height, "blocked cell")
        object.__setattr__(self, "blocked", blocked)

    def with_blocked(self, blocked: frozenset[Cell] | set[Cell]) -> OccupancyGrid:
        """Return a grid with the same dimensions and replacement occupancy."""
        return OccupancyGrid(self.width, self.height, frozenset(blocked))

    def is_blocked(self, cell: Cell) -> bool:
        _validate_cell(cell, self.width, self.height, "cell")
        return cell in self.blocked


@dataclass(frozen=True)
class PlanResult:
    """One planner run; ``path`` is empty and cost infinite when unreachable."""

    algorithm: str
    path: tuple[Cell, ...]
    cost: float
    expanded_nodes: int
    runtime_s: float

    @property
    def reachable(self) -> bool:
        return bool(self.path)


def astar(grid: OccupancyGrid, start: Cell, goal: Cell) -> PlanResult:
    """Find a shortest path with Manhattan-heuristic A* and unit edge costs."""
    return _search(grid, start, goal, "astar")


def dijkstra(grid: OccupancyGrid, start: Cell, goal: Cell) -> PlanResult:
    """Find a shortest path with Dijkstra's algorithm and unit edge costs."""
    return _search(grid, start, goal, "dijkstra")


def benchmark_shortest_paths(
    grid: OccupancyGrid, start: Cell, goal: Cell
) -> tuple[PlanResult, PlanResult]:
    """Run and return ``(A*, Dijkstra)`` metrics on identical inputs."""
    return astar(grid, start, goal), dijkstra(grid, start, goal)


@dataclass
class FullReplanBaseline:
    """Recompute a complete shortest path whenever occupancy changes.

    This intentionally simple baseline does not retain search state and is not
    an incremental planner. ``replan_count`` includes the initial plan.
    """

    grid: OccupancyGrid
    start: Cell
    goal: Cell
    algorithm: PlannerName = "astar"

    def __post_init__(self) -> None:
        if self.algorithm not in ("astar", "dijkstra"):
            raise ValueError("algorithm must be 'astar' or 'dijkstra'")
        self.result = self._plan(self.grid)
        self.replan_count = 1

    def _plan(self, grid: OccupancyGrid) -> PlanResult:
        planner = astar if self.algorithm == "astar" else dijkstra
        return planner(grid, self.start, self.goal)

    def update_grid(self, grid: OccupancyGrid) -> PlanResult:
        """Replan iff the grid differs; return the current result either way."""
        if not isinstance(grid, OccupancyGrid):
            raise TypeError("grid must be an OccupancyGrid")
        if grid != self.grid:
            self.result = self._plan(grid)
            self.grid = grid
            self.replan_count += 1
        return self.result


def _search(
    grid: OccupancyGrid, start: Cell, goal: Cell, algorithm: PlannerName
) -> PlanResult:
    if not isinstance(grid, OccupancyGrid):
        raise TypeError("grid must be an OccupancyGrid")
    _validate_cell(start, grid.width, grid.height, "start")
    _validate_cell(goal, grid.width, grid.height, "goal")
    started = perf_counter()
    if start in grid.blocked or goal in grid.blocked:
        return PlanResult(algorithm, (), inf, 0, perf_counter() - started)
    if start == goal:
        return PlanResult(algorithm, (start,), 0.0, 0, perf_counter() - started)

    frontier: list[tuple[int, int, int, int]] = []
    start_h = _manhattan(start, goal) if algorithm == "astar" else 0
    heappush(frontier, (start_h, 0, start[1], start[0]))
    costs: dict[Cell, int] = {start: 0}
    parents: dict[Cell, Cell] = {}
    expanded = 0

    while frontier:
        _, cost, y, x = heappop(frontier)
        current = (x, y)
        if cost != costs.get(current):
            continue
        expanded += 1
        if current == goal:
            path = _reconstruct(parents, goal)
            return PlanResult(algorithm, path, float(cost), expanded,
                              perf_counter() - started)
        for neighbor in _neighbors(current, grid):
            next_cost = cost + 1
            if next_cost >= costs.get(neighbor, 1 << 62):
                continue
            costs[neighbor] = next_cost
            parents[neighbor] = current
            heuristic = _manhattan(neighbor, goal) if algorithm == "astar" else 0
            heappush(frontier, (next_cost + heuristic, next_cost,
                                neighbor[1], neighbor[0]))

    return PlanResult(algorithm, (), inf, expanded, perf_counter() - started)


def _neighbors(cell: Cell, grid: OccupancyGrid) -> tuple[Cell, ...]:
    x, y = cell
    # Fixed order makes equal-cost path selection repeatable.
    candidates = ((x, y - 1), (x - 1, y), (x + 1, y), (x, y + 1))
    return tuple((nx, ny) for nx, ny in candidates
                 if 0 <= nx < grid.width and 0 <= ny < grid.height
                 and (nx, ny) not in grid.blocked)


def _manhattan(first: Cell, second: Cell) -> int:
    return abs(first[0] - second[0]) + abs(first[1] - second[1])


def _reconstruct(parents: dict[Cell, Cell], goal: Cell) -> tuple[Cell, ...]:
    route = [goal]
    while route[-1] in parents:
        route.append(parents[route[-1]])
    route.reverse()
    return tuple(route)


def _validate_cell(cell: Cell, width: int, height: int, name: str) -> None:
    if (not isinstance(cell, tuple) or len(cell) != 2
            or any(type(value) is not int for value in cell)):
        raise ValueError(f"{name} must be an (integer x, integer y) tuple")
    x, y = cell
    if not (0 <= x < width and 0 <= y < height):
        raise ValueError(f"{name} is outside the grid")
