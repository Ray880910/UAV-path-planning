# This file runs the basic charging planner across multiple patrol rounds.
from __future__ import annotations

from uav_routing.routing.baseline_basic import BasicChargingPlanner
from uav_routing.run_planner_rounds import run_planner

if __name__ == "__main__":
    run_planner(BasicChargingPlanner, "Greedy ECRACA")
