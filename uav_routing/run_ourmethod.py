# This file runs the proposed planner across multiple patrol rounds and thresholds.
from __future__ import annotations

import argparse
from dataclasses import replace

from uav_routing import config
from uav_routing.models import ProblemInstance
from uav_routing.routing.ourmethod import OurMethodPlanner
from uav_routing.utils.metrics import compute_summary
from uav_routing.utils.plotting import plot_route_with_batteries
from uav_routing.utils.runtime import (
    advance_problem_time,
    classify_nodes,
    depleted_nodes,
    format_duration,
    format_route,
    prepare_next_round,
    prompt_map_choice,
    prompt_percentage,
    prompt_positive_int,
    reset_uav,
    select_maps,
)

REST_SECONDS = 7 * 3600
ROUNDS = 1


#==========================================================================================
# Run the planner across the selected maps, rounds, and charging thresholds.

def main() -> None:
    global ROUNDS
    args = _parse_args()
    map_choice = args.map or prompt_map_choice()
    if args.rounds is not None and args.rounds <= 0:
        raise SystemExit("--rounds must be a positive integer.")
    if args.threshold is not None and (args.threshold < 0 or args.threshold > 100):
        raise SystemExit("--threshold must be between 0 and 100 (percent).")
    rounds = args.rounds if args.rounds is not None else prompt_positive_int("要跑幾 round？請輸入正整數: ", ROUNDS)
    ROUNDS = rounds
    threshold = (
        args.threshold / 100.0
        if args.threshold is not None
        else prompt_percentage("請輸入充電 threshold (%), 例如 20: ", config.THRESHOLDS.charging_threshold)
    )
    maps = select_maps(map_choice)

    thresholds = [threshold]
    original_thresholds = config.THRESHOLDS
    for map_name, mcu_def in maps:
        print(f"\n######## {map_name} ########")
        summary_by_threshold: dict[int, list[dict[str, float]]] = {}
        for threshold in thresholds:
            config.THRESHOLDS = replace(config.THRESHOLDS, charging_threshold=threshold)
            print(f"\n===== Charging threshold: {threshold * 100:.0f}% =====")
            problem = ProblemInstance.from_config(mcu_def)
            per_round: list[dict[str, float]] = []

            for round_idx in range(1, ROUNDS + 1):
                print(f"\n=== Round {round_idx} ===")
                charging_set, next_set = classify_nodes(problem)
                pre_map = f"{map_name}_round_{round_idx}_pre_map_{int(threshold * 100)}.png"
                plot_route_with_batteries(
                    problem,
                    pre_map,
                    charging_set=charging_set,
                    next_set=next_set,
                    font_scale=2.0,
                    extra_right_margin=200,
                )
                print(f"Saved pre-flight map to {pre_map}")

                reset_uav(problem)
                planner = OurMethodPlanner(problem)
                result = planner.plan()
                stats = compute_summary(result, problem, len(problem.mcus))
                route_str, has_charge = format_route(result.route, result.metadata.get("charged_nodes", []))
                print("ECRACA route:", route_str)
                print(f"Energy used: {result.total_energy:.2f}")
                print(f"Visited: {len(result.visited)}")
                n_safe = result.metadata.get("n_safe")
                if n_safe is not None:
                    print(f"n_safe (safe charging capacity): {n_safe}")
                n_max = result.metadata.get("n_max")
                if n_max is not None:
                    print(f"n_max (max charging capacity): {n_max}")
                flight_energy = result.metadata.get("flight_energy")
                charging_energy = result.metadata.get("charging_energy")
                flight_time = result.metadata.get("flight_time")
                charging_time = result.metadata.get("charging_time")
                if flight_energy is not None and charging_energy is not None:
                    print(f"Flight energy: {flight_energy:.2f}")
                    print(f"Charging energy: {charging_energy:.2f}")
                if flight_time is not None and charging_time is not None:
                    print(f"Flight duration: {format_duration(flight_time)}")
                    print(f"Charging duration: {format_duration(charging_time)}")
                for key, value in stats.items():
                    print(f"{key}: {value:.3f}")
                if has_charge:
                    print("Note: * marks MCU nodes that were charged.")
                _print_construction_log(result)

                final_instance: ProblemInstance = result.metadata["final_instance"]
                charged_nodes = result.metadata.get("charged_nodes", [])
                per_round.append(
                    {
                        "energy_per_visit": result.metadata.get("flight_energy", 0.0)
                        / max(1, len(result.visited)),
                        "depleted": len(depleted_nodes(final_instance, REST_SECONDS)),
                        "visited": len(result.visited),
                        "charged": len(charged_nodes),
                        "charge_percent_total": result.metadata.get("charge_percent_total", 0.0),
                        "charge_events": result.metadata.get("charge_events", 0.0),
                        "flight_distance": result.metadata.get("flight_distance", 0.0),
                    }
                )
                route_map = f"{map_name}_round_{round_idx}_route_{int(threshold * 100)}.png"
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
            summary_by_threshold[int(threshold * 100)] = per_round
        _print_threshold_summary(summary_by_threshold)
    config.THRESHOLDS = original_thresholds

#==========================================================================================
# Parse command-line arguments for map, round count, and charging threshold.

def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run ECRACA planner across rounds.")
    parser.add_argument(
        "--map",
        choices=["map1", "map2", "map3", "all"],
        default=None,
        help="Which map to run. If omitted, choose interactively.",
    )
    parser.add_argument(
        "--rounds",
        type=int,
        default=None,
        help="How many rounds to run. If omitted, choose interactively.",
    )
    parser.add_argument(
        "--threshold",
        type=float,
        default=None,
        help="Charging threshold in percent (0-100). If omitted, choose interactively.",
    )
    return parser.parse_args()


PHASE_LABELS = {
    "charging_set": "Charging set",
    "next_charging_set": "Next charging set",
    "relay": "Relay insertion",
    "remaining_nodes": "Remaining nodes",
    "three_opt": "3-opt",
    "target_adjust": "Target adjust",
}


#==========================================================================================
# Print the planner action log in a readable step-by-step format.

def _print_construction_log(result) -> None:
    log = result.metadata.get("action_log", [])
    if not log:
        return
    print("\nRoute construction log:")
    for idx, entry in enumerate(log, 1):
        phase = PHASE_LABELS.get(entry["phase"], entry["phase"])
        node = entry["node"] or "N/A"
        before = " -> ".join(entry["route_before"]) if entry["route_before"] else "(empty)"
        after = " -> ".join(entry["route_after"]) if entry["route_after"] else "(empty)"
        note = entry.get("note", "")
        if entry["phase"] == "relay":
            details = entry.get("details", {})
            edge = details.get("edge")
            delta = details.get("delta")
            actual = details.get("actual_delta")
            extra = ""
            if edge:
                extra = f" relay for {edge[0]}->{edge[1]}"
            if delta is not None:
                extra += f" (ΔE={delta:.1f})"
            if actual is not None:
                extra += f", actual ΔEnergy={actual:.1f}"
            if extra:
                note = extra.strip()
        total_energy = entry.get("total_energy")
        flight_energy = entry.get("flight_energy")
        charging_energy = entry.get("charging_energy")
        energy_suffix = ""
        if total_energy is not None:
            energy_suffix += f" | cumulative energy: {total_energy:.2f}"
        if flight_energy is not None:
            energy_suffix += f" | flight: {flight_energy:.2f}"
        if charging_energy is not None:
            energy_suffix += f" | charging: {charging_energy:.2f}"
        print(f"{idx:02d}. [{phase}] node: {node} | {note}{energy_suffix}")
        print(f"    before: {before}")
        print(f"    after : {after}")


#==========================================================================================
# Print an average summary table for each tested charging threshold.

def _print_threshold_summary(summary_by_threshold: dict[int, list[dict[str, float]]]) -> None:
    if not summary_by_threshold:
        return
    print("\n=== Threshold comparison (average across rounds) ===")
    header = [
        "Threshold",
        "energy/visit",
        "depleted",
        "visited",
        "charged",
        "charge % per event",
        "flight distance",
    ]
    rows = []
    for threshold in sorted(summary_by_threshold.keys()):
        entries = summary_by_threshold[threshold]
        n = len(entries) or 1
        energy_per_visit = sum(item.get("energy_per_visit", 0.0) for item in entries) / n
        depleted = sum(item.get("depleted", 0.0) for item in entries) / n
        visited = sum(item.get("visited", 0.0) for item in entries) / n
        charged = sum(item.get("charged", 0.0) for item in entries) / n
        total_pct = sum(item.get("charge_percent_total", 0.0) for item in entries)
        total_events = sum(item.get("charge_events", 0.0) for item in entries)
        charge_avg = total_pct / max(1.0, total_events)
        flight_dist = sum(item.get("flight_distance", 0.0) for item in entries) / n
        rows.append(
            [
                f"{threshold}%",
                f"{energy_per_visit:.1f}",
                f"{depleted:.2f}",
                f"{visited:.2f}",
                f"{charged:.2f}",
                f"{charge_avg:.2f}",
                f"{flight_dist:.1f}",
            ]
        )
    _print_table(header, rows)


#==========================================================================================
# Print an aligned plain-text table.

def _print_table(header: list[str], rows: list[list[str]]) -> None:
    widths = [len(col) for col in header]
    for row in rows:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], len(cell))

    #======================================================================================
    # Format one table row using the computed column widths.

    def fmt(row: list[str]) -> str:
        return " | ".join(cell.ljust(widths[i]) for i, cell in enumerate(row))

    print(fmt(header))
    print("-+-".join("-" * w for w in widths))
    for row in rows:
        print(fmt(row))


if __name__ == "__main__":
    main()
