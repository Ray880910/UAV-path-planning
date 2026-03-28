# This file runs the NJNP planner across multiple patrol rounds.
from __future__ import annotations

from uav_routing.routing.baseline_njnp import NJNPPlanner
from uav_routing.run_planner_rounds import run_planner

if __name__ == "__main__":
    run_planner(NJNPPlanner, "NJNP")
