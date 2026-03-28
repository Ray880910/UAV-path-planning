# This file runs one planner class across multiple rounds on the default map.
from __future__ import annotations

from uav_routing import config
from uav_routing.config import DEFAULT_MCUS
from uav_routing.models import ProblemInstance
from uav_routing.sim.simulator import simulate_route
from uav_routing.utils.metrics import compute_summary
from uav_routing.utils.plotting import plot_route_with_batteries
from uav_routing.utils.runtime import (
    advance_problem_time,
    classify_nodes,
    format_duration,
    format_route,
    prepare_next_round,
    reset_uav,
)

REST_SECONDS = 7 * 3600
ROUNDS = 5


#==========================================================================================
# Execute one planner across repeated rounds and save round-by-round outputs.

def run_planner(planner_cls, name: str) -> None:
    print(f"Running {name} for {ROUNDS} rounds")
    problem = ProblemInstance.from_config(DEFAULT_MCUS)
    for round_idx in range(1, ROUNDS + 1):
        print(f"\n=== Round {round_idx} ({name}) ===")
        charging_set, next_set = classify_nodes(problem)
        pre_map = f"{name.lower().replace(' ', '_')}_round_{round_idx}_pre_map.png"
        plot_route_with_batteries(
            problem,
            pre_map,
            charging_set=charging_set,
            next_set=next_set,
        )
        print(f"Saved pre-flight map to {pre_map}")

        reset_uav(problem)
        planner = planner_cls(problem)
        result = planner.plan()
        result, final_instance = _ensure_metrics(result, problem)
        stats = compute_summary(result, problem, len(problem.mcus))
        route_str, has_charge = format_route(result.route, result.metadata.get("charged_nodes", []))
        print("Route:", route_str)
        print(f"Energy used: {result.total_energy:.2f}")
        print(f"Visited: {len(result.visited)}")
        flight_energy = result.metadata.get("flight_energy")
        charging_energy = result.metadata.get("charging_energy")
        if flight_energy is not None and charging_energy is not None:
            print(f"Flight energy: {flight_energy:.2f}")
            print(f"Charging energy: {charging_energy:.2f}")
        for key, value in stats.items():
            print(f"{key}: {value:.3f}")
        if has_charge:
            print("Note: * marks nodes that were charged.")

        charged_nodes = result.metadata.get("charged_nodes", [])
        route_map = f"{name.lower().replace(' ', '_')}_round_{round_idx}_route.png"
        plot_route_with_batteries(
            final_instance,
            route_map,
            route=result.route,
            charged_nodes=charged_nodes,
        )
        print(f"Saved route map to {route_map}")

        problem = final_instance
        prepare_next_round(problem)

        if round_idx < ROUNDS:
            advance_problem_time(problem, REST_SECONDS)
            print(f"Resting for {format_duration(REST_SECONDS)} before next round.")


#==========================================================================================
# Recompute route metrics with the shared simulator when the planner omits them.

def _ensure_metrics(result, problem: ProblemInstance):
    charge_nodes = set(result.metadata.get("charged_nodes", []))
    charge_target = result.metadata.get("charge_target", config.ENERGY.charge_target)
    sim_instance = problem.clone()
    sim = simulate_route(sim_instance, result.route, charge_nodes, charge_target=charge_target)
    if sim.feasible:
        result.metadata["flight_energy"] = sim.flight_energy
        result.metadata["charging_energy"] = sim.charging_energy
        result.metadata["final_instance"] = sim.instance
        result.total_energy = sim.total_energy
        result.total_time = sim.total_time
        result.visited = list(sim.visited)
        return result, sim.instance
    final_instance = result.metadata.get("final_instance", problem)
    return result, final_instance


__all__ = ["run_planner"]
