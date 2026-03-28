# This file compares several planners on the default MCU map.
from __future__ import annotations

from uav_routing.config import DEFAULT_MCUS
from uav_routing.models import ProblemInstance
from uav_routing.routing.baseline_basic import BasicChargingPlanner
from uav_routing.routing.baseline_njnp import NJNPPlanner
from uav_routing.routing.baseline_virtual import VirtualDistancePlanner
from uav_routing.routing.ourmethod import OurMethodPlanner
from uav_routing.utils.metrics import compute_summary
from uav_routing.utils.runtime import format_route


#==========================================================================================
# Run one planner on the default map and print summary metrics.

def run_planner(planner_cls, name: str) -> dict[str, float]:
    problem = ProblemInstance.from_config(DEFAULT_MCUS)
    planner = planner_cls(problem)
    result = planner.plan()
    stats = compute_summary(result, problem, len(problem.mcus))
    print(f"\n{name} planner")
    route_str, has_charge = format_route(result.route, result.metadata.get("charged_nodes", []))
    print("Route:", route_str)
    if has_charge:
        print("  Note: * marks MCU nodes that received charging.")
    print(f"Energy: {result.total_energy:.2f}\tTime: {result.total_time:.2f}\tVisited: {len(result.visited)}")
    for key, value in stats.items():
        print(f"  {key}: {value:.3f}")
    return stats


#==========================================================================================
# Execute the configured planner comparison sequence.

def main() -> None:
    run_planner(OurMethodPlanner, "ECRACA")
    run_planner(BasicChargingPlanner, "Greedy ECRACA")
    run_planner(NJNPPlanner, "NJNP (nearest with charging)")
    run_planner(VirtualDistancePlanner, "Virtual distance")


if __name__ == "__main__":
    main()
