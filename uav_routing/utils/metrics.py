# This file computes shared planner evaluation metrics.
from __future__ import annotations

from typing import Dict, Iterable, Sequence

from ..models import ProblemInstance, euclidean
from ..routing import PlannerResult


#==========================================================================================
# Compute the total geometric path length of a closed UAV route.

def total_path_length(route: Sequence[str], problem: ProblemInstance) -> float:
    length = 0.0
    prev = problem.uav.pos
    for node in route:
        coords = problem.mcus[node].coords if node in problem.mcus else prev
        length += euclidean(prev, coords)
        prev = coords
    length += euclidean(prev, problem.uav.pos)
    return length


#==========================================================================================
# Build a compact summary of route quality metrics for a planner result.

def compute_summary(
    result: PlannerResult,
    problem: ProblemInstance,
    total_nodes: int,
) -> Dict[str, float]:
    visited_ratio = len(result.visited) / max(1, total_nodes)
    energy_per_node = result.total_energy / max(1, len(result.visited))
    path_length = total_path_length(result.route, problem)
    return {
        "visited_ratio": visited_ratio,
        "energy_per_node": energy_per_node,
        "path_length": path_length,
        "avg_speed": path_length / max(result.total_time, 1e-6),
    }


__all__ = ["total_path_length", "compute_summary"]
