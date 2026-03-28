# This file compares OR-Tools route selection against the in-house planner.

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Dict, List, Tuple

from ortools.sat.python import cp_model
from matplotlib import font_manager
import matplotlib.pyplot as plt

from . import config
from .energy import energy_for_charging, flight_energy_between, landing_energy
from .models import ProblemInstance, euclidean
from .routing.ourmethod import OurMethodPlanner
from .sim.simulator import simulate_route
from .utils.plotting import plot_route_with_batteries
from .utils.runtime import advance_problem_time, classify_nodes, depleted_nodes

MAP_SIZE = 600
MCU_NAMES = ["A", "B", "C", "D", "E", "F"]
REST_SECONDS = 7 * 3600
ENERGY_BUDGET = 95000.0
SCALE = 100
ROUNDS = 100


@dataclass(frozen=True)
class OrtoolsResult:
    route: List[str]
    charged_nodes: List[str]
    energy_total: float
    energy_flight: float
    energy_charging: float
    visited: int


#==========================================================================================
# Build the small comparison MCU map used by this experiment.

def _build_mcus() -> Dict[str, Dict[str, float | Tuple[float, float]]]:
    base = config.DEFAULT_MCUS
    coords: Dict[str, Tuple[float, float]] = {
        "A": (80.0, 80.0),
        "B": (520.0, 110.0),
        "C": (320.0, 210.0),
        "D": (140.0, 440.0),
        "E": (460.0, 420.0),
        "F": (300.0, 520.0),
    }
    mcu_def: Dict[str, Dict[str, float | Tuple[float, float]]] = {}
    for name in MCU_NAMES:
        info = base[name]
        mcu_def[name] = {
            "coords": coords[name],
            "battery_capacity": float(info["battery_capacity"]),
            "consumption_rate": float(info["consumption_rate"]),
        }
    return mcu_def


#==========================================================================================
# Build one problem instance configured for the comparison experiment.

def _build_problem() -> ProblemInstance:
    problem = ProblemInstance.from_config(_build_mcus())
    problem.uav.remaining_energy = ENERGY_BUDGET
    return problem


#==========================================================================================
# Convert floating-point energy to the scaled integer representation used by CP-SAT.

def _energy_scaled(value: float) -> int:
    return int(round(value * SCALE))


#==========================================================================================
# Solve the comparison routing problem with OR-Tools under the shared energy model.

def _solve_with_ortools(
    problem: ProblemInstance,
    must_charge: set[str],
    charge_target: float,
) -> OrtoolsResult:
    nodes = ["HOME"] + MCU_NAMES
    coords = [config.UAV_DEFAULTS.home_position] + [
        problem.mcus[name].coords for name in MCU_NAMES
    ]
    n = len(nodes)
    model = cp_model.CpModel()

    arc: Dict[Tuple[int, int], cp_model.IntVar] = {}
    circuit: List[Tuple[int, int, cp_model.IntVar]] = []
    for i in range(n):
        for j in range(n):
            if i == j:
                if i == 0:
                    continue
                var = model.new_bool_var(f"arc_{i}_{j}")
                arc[(i, j)] = var
                circuit.append((i, j, var))
                continue
            var = model.new_bool_var(f"arc_{i}_{j}")
            arc[(i, j)] = var
            circuit.append((i, j, var))
    model.add_circuit(circuit)

    visit: Dict[int, cp_model.IntVar] = {}
    for i in range(1, n):
        visit[i] = model.new_bool_var(f"visit_{i}")
        model.add(visit[i] + arc[(i, i)] == 1)

    charge: Dict[int, cp_model.IntVar] = {}
    for i in range(1, n):
        charge[i] = model.new_bool_var(f"charge_{i}")
        model.add(charge[i] <= visit[i])

    for i, name in enumerate(MCU_NAMES, start=1):
        if name in must_charge:
            model.add(charge[i] == 1)

    energy_terms: List[cp_model.LinearExpr] = []
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            arc_var = arc[(i, j)]
            dist = euclidean(coords[i], coords[j])
            if j == 0:
                for a in (0, 1):
                    if i == 0 and a == 0:
                        continue
                    if i == 0:
                        start_is_charging = True
                    else:
                        start_is_charging = bool(a)
                    energy = flight_energy_between(dist, start_is_charging, False)[0]
                    energy_int = _energy_scaled(energy)
                    z = model.new_bool_var(f"arc_{i}_{j}_c{a}0")
                    if i == 0:
                        model.add(z <= arc_var)
                        model.add(z >= arc_var)
                    else:
                        lit_i = charge[i] if a == 1 else charge[i].Not()
                        model.add(z <= arc_var)
                        model.add(z <= lit_i)
                        model.add(z >= arc_var + lit_i - 1)
                    energy_terms.append(energy_int * z)
                continue
            for a in (0, 1):
                for b in (0, 1):
                    if i == 0 and a == 0:
                        continue
                    if i == 0:
                        start_is_charging = True
                    else:
                        start_is_charging = bool(a)
                    end_is_charging = bool(b)
                    energy = flight_energy_between(dist, start_is_charging, end_is_charging)[0]
                    energy_int = _energy_scaled(energy)
                    z = model.new_bool_var(f"arc_{i}_{j}_c{a}{b}")
                    lit_i = None if i == 0 else (charge[i] if a == 1 else charge[i].Not())
                    lit_j = charge[j] if b == 1 else charge[j].Not()
                    model.add(z <= arc_var)
                    if i != 0:
                        model.add(z <= lit_i)
                    model.add(z <= lit_j)
                    if i == 0:
                        model.add(z >= arc_var + lit_j - 1)
                    else:
                        model.add(z >= arc_var + lit_i + lit_j - 2)
                    energy_terms.append(energy_int * z)

    for i, name in enumerate(MCU_NAMES, start=1):
        node = problem.mcus[name]
        target = min(100.0, charge_target)
        delta = max(0.0, target - node.battery_capacity)
        charge_energy = _energy_scaled(energy_for_charging(delta))
        energy_terms.append(charge_energy * charge[i])

    landing_cost = _energy_scaled(landing_energy())
    total_energy = sum(energy_terms) + landing_cost
    budget = _energy_scaled(ENERGY_BUDGET)
    model.add(total_energy <= budget)
    model.add(sum(visit.values()) >= 1)

    visit_sum = sum(visit.values())
    big_m = budget + 1
    model.maximize(visit_sum * big_m - total_energy)

    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = 10.0
    for _ in range(30):
        status = solver.solve(model)
        if status not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
            return OrtoolsResult([], [], float("inf"), 0.0, 0.0, 0)

        next_node = {}
        for (i, j), var in arc.items():
            if solver.value(var) == 1:
                next_node[i] = j
        route: List[str] = []
        current = 0
        while True:
            current = next_node[current]
            if current == 0:
                break
            route.append(nodes[current])
        charged_nodes = [
            nodes[i] for i in range(1, n) if solver.value(charge[i]) == 1
        ]
        sim = simulate_route(problem, route, charge_nodes=charged_nodes, charge_target=charge_target)
        if not _depleted_nodes_after_rest(sim.instance, REST_SECONDS):
            spent = ENERGY_BUDGET - sim.remaining_energy
            return OrtoolsResult(
                route,
                charged_nodes,
                spent,
                sim.flight_energy,
                sim.charging_energy,
                len(sim.visited),
            )

        active_vars = [var for var in arc.values() if solver.value(var) == 1]
        active_vars += [charge[i] for i in range(1, n) if solver.value(charge[i]) == 1]
        if not active_vars:
            return OrtoolsResult([], [], float("inf"), 0.0, 0.0, 0)
        model.add(sum(active_vars) <= len(active_vars) - 1)
    return OrtoolsResult([], [], float("inf"), 0.0, 0.0, 0)


#==========================================================================================
# Run the in-house planner and normalize its outputs for comparison.

def _run_ourmethod(
    problem: ProblemInstance,
) -> tuple[List[str], List[str], float, float, float, float, int]:
    planner = OurMethodPlanner(problem)
    result = planner.plan()
    charged = list(result.metadata["charged_nodes"])
    sim = simulate_route(problem, result.route, charge_nodes=charged, charge_target=result.metadata["charge_target"])
    spent = ENERGY_BUDGET - sim.remaining_energy
    charge_target = float(result.metadata.get("charge_target", config.ENERGY.charge_target))
    return (
        result.route,
        charged,
        spent,
        sim.flight_energy,
        sim.charging_energy,
        charge_target,
        len(sim.visited),
    )

#==========================================================================================
# Check which MCU nodes would be depleted after an additional rest period.

def _depleted_nodes_after_rest(problem: ProblemInstance, rest_seconds: float) -> list[str]:
    test = problem.clone()
    advance_problem_time(test, rest_seconds)
    return depleted_nodes(test, 0.0)


#==========================================================================================
# Execute the full OR-Tools versus in-house multi-round comparison workflow.

def main() -> None:
    original_uav_defaults = config.UAV_DEFAULTS
    config.UAV_DEFAULTS = replace(config.UAV_DEFAULTS, initial_energy=ENERGY_BUDGET)
    base = _build_problem()
    ortools_problem = base.clone()
    our_problem = base.clone()

    print("Map size:", f"{MAP_SIZE}x{MAP_SIZE}")
    print("REST_SECONDS:", REST_SECONDS)
    print("Energy budget:", ENERGY_BUDGET)
    print("Rounds:", ROUNDS)

    ortools_visits: List[int] = []
    our_visits: List[int] = []
    ortools_flight_per_visit: List[float] = []
    our_flight_per_visit: List[float] = []
    try:
        for round_idx in range(1, ROUNDS + 1):
            print(f"\n=== Round {round_idx} ===")
            ortools_problem.uav.remaining_energy = ENERGY_BUDGET
            ortools_problem.uav.pos = config.UAV_DEFAULTS.home_position
            our_problem.uav.remaining_energy = ENERGY_BUDGET
            our_problem.uav.pos = config.UAV_DEFAULTS.home_position

            charging_set, next_set = classify_nodes(ortools_problem)
            pre_map_ortools = f"round_{round_idx}_pre_map_ortools.png"
            plot_route_with_batteries(
                ortools_problem,
                pre_map_ortools,
                charging_set=charging_set,
                next_set=next_set,
                font_scale=1.5,
                extra_right_margin=200,
            )
            print(f"Saved pre-flight map to {pre_map_ortools}")

            charging_set, next_set = classify_nodes(our_problem)
            pre_map_our = f"round_{round_idx}_pre_map_ourmethod.png"
            plot_route_with_batteries(
                our_problem,
                pre_map_our,
                charging_set=charging_set,
                next_set=next_set,
                font_scale=1.5,
                extra_right_margin=200,
            )
            print(f"Saved pre-flight map to {pre_map_our}")

            (
                our_route,
                our_charged,
                our_energy,
                our_flight,
                our_charging,
                our_charge_target,
                our_visited,
            ) = _run_ourmethod(our_problem)
            ortools = _solve_with_ortools(
                ortools_problem,
                set(our_charged),
                our_charge_target,
            )

            print("OR-Tools result")
            print("  visited:", ortools.visited)
            print("  route:", ortools.route)
            print("  charged:", ortools.charged_nodes)
            print("  charge target:", f"{our_charge_target:.1f}%")
            print("  energy (flight):", f"{ortools.energy_flight:.2f}")
            print("  energy (charging):", f"{ortools.energy_charging:.2f}")
            print("  energy (total):", f"{ortools.energy_total:.2f}")

            print("OurMethod result")
            print("  visited:", our_visited)
            print("  route:", our_route)
            print("  charged:", our_charged)
            print("  charge target:", f"{our_charge_target:.1f}%")
            print("  energy (flight):", f"{our_flight:.2f}")
            print("  energy (charging):", f"{our_charging:.2f}")
            print("  energy (total):", f"{our_energy:.2f}")

            ortools_sim = simulate_route(
                ortools_problem,
                ortools.route,
                charge_nodes=ortools.charged_nodes,
                charge_target=our_charge_target,
            )
            ortools_problem = ortools_sim.instance
            ortools_depleted = _depleted_nodes_after_rest(ortools_problem, REST_SECONDS)
            print("  depleted after rest (ortools):", len(ortools_depleted))
            if _depleted_nodes_after_rest(ortools_problem, REST_SECONDS):
                print("WARNING: OR-Tools solution leaves depleted MCU after rest.")
            route_map_ortools = f"round_{round_idx}_route_ortools.png"
            plot_route_with_batteries(
                ortools_problem,
                route_map_ortools,
                route=ortools.route,
                charged_nodes=ortools.charged_nodes,
            )
            print(f"Saved route map to {route_map_ortools}")

            our_sim = simulate_route(
                our_problem,
                our_route,
                charge_nodes=our_charged,
                charge_target=our_charge_target,
            )
            our_problem = our_sim.instance
            our_depleted = _depleted_nodes_after_rest(our_problem, REST_SECONDS)
            print("  depleted after rest (ourmethod):", len(our_depleted))
            route_map_our = f"round_{round_idx}_route_ourmethod.png"
            plot_route_with_batteries(
                our_problem,
                route_map_our,
                route=our_route,
                charged_nodes=our_charged,
            )
            print(f"Saved route map to {route_map_our}")

            ortools_visits.append(ortools.visited)
            our_visits.append(our_visited)
            ortools_flight_per_visit.append(
                ortools.energy_flight / max(1, ortools.visited)
            )
            our_flight_per_visit.append(
                our_flight / max(1, our_visited)
            )

            if round_idx < ROUNDS:
                advance_problem_time(ortools_problem, REST_SECONDS)
                advance_problem_time(our_problem, REST_SECONDS)
    finally:
        config.UAV_DEFAULTS = original_uav_defaults

    _set_plot_font()
    rounds = list(range(1, ROUNDS + 1))
    plt.figure(figsize=(8, 4.5))
    plt.plot(rounds, ortools_visits, marker="o", label="CP-SAT")
    plt.plot(rounds, our_visits, marker="o", label="ECRACA")
    plt.xlabel("Patrol")
    plt.ylabel("Visited MCUs")
    max_visits = max(ortools_visits + our_visits + [0])
    plt.yticks(range(0, max_visits + 1, 1))
    
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig("compare_rounds_visited.png", dpi=160)
    plt.close()

    plt.figure(figsize=(8, 4.5))
    plt.plot(rounds, ortools_flight_per_visit, marker="o", label="CP-SAT")
    plt.plot(rounds, our_flight_per_visit, marker="o", label="ECRACA")
    plt.xlabel("Patrol")
    plt.ylabel("Flight energy(Joule) / Per visit")
    
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig("compare_rounds_flight_per_visit.png", dpi=160)
    plt.close()

    avg_ortools_visits = sum(ortools_visits) / max(1, len(ortools_visits))
    avg_our_visits = sum(our_visits) / max(1, len(our_visits))
    avg_ortools_fpv = sum(ortools_flight_per_visit) / max(1, len(ortools_flight_per_visit))
    avg_our_fpv = sum(our_flight_per_visit) / max(1, len(our_flight_per_visit))
    print("\n=== Round averages ===")
    print(f"OR-Tools avg visited: {avg_ortools_visits:.2f}")
    print(f"OurMethod avg visited: {avg_our_visits:.2f}")
    print(f"OR-Tools avg flight energy/visit: {avg_ortools_fpv:.2f}")
    print(f"OurMethod avg flight energy/visit: {avg_our_fpv:.2f}")


#==========================================================================================
# Configure matplotlib to use a Times-like font when available.

def _set_plot_font() -> None:
    plt.rcParams["font.size"] = plt.rcParams["font.size"] * 1.5
    for path in (
        "/Library/Fonts/Times New Roman.ttf",
        "/System/Library/Fonts/Times.ttc",
        "/System/Library/Fonts/Supplemental/Times New Roman.ttf",
    ):
        try:
            font_manager.fontManager.addfont(path)
            plt.rcParams["font.family"] = "Times New Roman"
            return
        except Exception:
            continue
    plt.rcParams["font.family"] = "Times New Roman"


if __name__ == "__main__":
    main()
