# This file compares multiple planners across repeated patrol rounds and exports summaries.
from __future__ import annotations

import argparse
import math

from uav_routing import config
from uav_routing.models import ProblemInstance
from uav_routing.routing.baseline_basic import BasicChargingPlanner
from uav_routing.routing.baseline_njnp import NJNPPlanner
from uav_routing.routing.baseline_virtual import VirtualDistancePlanner
from uav_routing.routing.ourmethod import OurMethodPlanner
from uav_routing.sim.simulator import simulate_route
from uav_routing.utils.plotting import Image, ImageDraw, ImageFont
from uav_routing.utils.runtime import (
    advance_problem_time,
    depleted_nodes,
    format_duration,
    format_route,
    prompt_map_choice,
    prompt_positive_int,
    prepare_next_round,
    reset_uav,
    select_maps,
)

ROUNDS = 1
REST_SECONDS = 7 * 3600
PLOT_FONT_SCALE = 3.0
LEGEND_SPACING_SCALE = 1.5
EXTRA_X_MARGIN = 25
PATROL_TICKS = [0, 20, 40, 60, 80, 100]
VISITED_Y_TICKS = [0, 5, 10, 15, 20]
Y_AXIS_HEADROOM = 1.2
PLOT_TOP_PADDING = 50


#==========================================================================================
# Load a Times-style font when available and fall back to the default PIL font.

def _load_font(size: int):
    for path in (
        "/Library/Fonts/Times New Roman.ttf",
        "/System/Library/Fonts/Times.ttc",
        "/System/Library/Fonts/Supplemental/Times New Roman.ttf",
    ):
        try:
            return ImageFont.truetype(path, size)
        except Exception:
            continue
    return ImageFont.load_default()


#==========================================================================================
# Run the full multi-planner comparison workflow for the selected maps and rounds.

def main() -> None:
    global ROUNDS
    args = _parse_args()
    map_choice = args.map or prompt_map_choice()
    if args.rounds is not None and args.rounds <= 0:
        raise SystemExit("--rounds must be a positive integer.")
    rounds = args.rounds if args.rounds is not None else prompt_positive_int("要跑幾 round？請輸入正整數: ", ROUNDS)
    ROUNDS = rounds
    planners = [
        (OurMethodPlanner, "ECRACA"),
        (BasicChargingPlanner, "Greedy ECRACA"),
        (NJNPPlanner, "NJNP"),
        (VirtualDistancePlanner, "Virtual distance"),
    ]
    maps = select_maps(map_choice)
    map_averages: dict[str, dict[str, dict[str, float]]] = {}
    for map_name, mcu_def in maps:
        print(f"\n######## {map_name} ########")
        summary: dict[str, list[dict[str, float]]] = {}
        for planner_cls, name in planners:
            print(f"\n===== {name} planner =====")
            summary[name] = run_rounds(planner_cls, name, mcu_def)
        _print_energy_table(planners, summary, map_name)
        _print_depleted_table(planners, summary, map_name)
        _print_charged_table(planners, summary, map_name)
        _print_visit_table(planners, summary, map_name)
        map_averages[map_name] = _compute_overall_averages(summary, planners)
        _print_overall_averages(planners, summary, map_name)
        _plot_energy_breakdown(summary, map_name)
    _print_aggregate_map_averages(planners, map_averages)


#==========================================================================================
# Parse command-line arguments for map choice and round count.

def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Compare planners across rounds.")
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
    return parser.parse_args()


#==========================================================================================
# Execute one planner across multiple rounds and collect per-round statistics.

def run_rounds(planner_cls, name: str, mcu_def) -> list[dict[str, float]]:
    problem = ProblemInstance.from_config(mcu_def)
    per_round: list[dict[str, float]] = []
    for round_idx in range(1, ROUNDS + 1):
        print(f"\n--- Round {round_idx} ---")
        reset_uav(problem)
        planner = planner_cls(problem)
        result = planner.plan()
        final_instance = result.metadata.get("final_instance", problem)
        charged_nodes = result.metadata.get("charged_nodes", [])
        route_str, _ = format_route(result.route, charged_nodes)
        route_str = route_str or "(empty)"
        stats = _collect_stats(result, final_instance, charged_nodes, REST_SECONDS)
        print(f"Route: {route_str}")
        print(f"Energy used: {result.total_energy:.2f}")
        print(
            f"Flight energy: {stats['flight_energy']:.2f} | Charging energy: {stats['charging_energy']:.2f}"
        )
        print(
            f"Flight duration: {stats['flight_duration']} | Charging duration: {stats['charging_duration']}"
        )
        print(
            f"Visited nodes: {stats['visited']} | Charged nodes: {stats['charged']}"
        )
        if stats["depleted"]:
            depleted_list = ", ".join(stats["depleted"])
            print(
                f"Depleted nodes ({len(stats['depleted'])}): {depleted_list}"
            )
        else:
            print("Depleted nodes: none")

        energy_per_visit = stats["flight_energy"] / max(1, len(result.visited))
        per_round.append(
            {
                "energy_per_visit": energy_per_visit,
                "depleted_count": len(stats["depleted"]),
                "charged_count": stats["charged"],
                "visited_count": len(result.visited),
                "charge_percent_total": result.metadata.get("charge_percent_total", 0.0),
                "charge_events": result.metadata.get("charge_events", 0),
                "flight_distance": result.metadata.get("flight_distance", 0.0),
                "flight_energy": stats.get("flight_energy", 0.0),
                "takeoff_landing_energy": result.metadata.get("takeoff_landing_energy", 0.0),
                "charging_energy": stats.get("charging_energy", 0.0),
            }
        )

        problem = final_instance
        prepare_next_round(problem)
        if round_idx < ROUNDS:
            advance_problem_time(problem, REST_SECONDS)
    return per_round


#==========================================================================================
# Collect the shared per-round statistics needed by reports and plots.

def _collect_stats(result, instance: ProblemInstance, charged_nodes, rest_seconds: float) -> dict[str, object]:
    flight_energy = result.metadata.get("flight_energy", 0.0)
    charging_energy = result.metadata.get("charging_energy", 0.0)
    flight_time = result.metadata.get("flight_time")
    charging_time = result.metadata.get("charging_time")
    return {
        "flight_energy": flight_energy,
        "charging_energy": charging_energy,
        "flight_duration": format_duration(flight_time),
        "charging_duration": format_duration(charging_time),
        "visited": len(result.visited),
        "charged": len(charged_nodes),
        "depleted": depleted_nodes(instance, rest_seconds),
    }


#==========================================================================================
# Print and plot flight-energy-per-visit values across rounds.

def _print_energy_table(planners, summary, map_name: str) -> None:
    print("\n=== Flight energy per visit by round (flight energy/visit) ===")
    header = ["Round"] + [name for _, name in planners]
    rows = []
    series = {name: [] for _, name in planners}
    for r in range(ROUNDS):
        row = [str(r + 1)]
        for _, name in planners:
            val = summary[name][r]["energy_per_visit"]
            row.append(f"{val:.1f}")
            series[name].append(val)
        rows.append(row)
    _print_table(header, rows)
    _plot_line_chart(
        series,
        "Flight energy per visit by round",
        "Patrol",
        "Flight energy(Joule)/Per visit",
        f"energy_per_visit_{map_name}.png",
        tick_step=10000,
        x_ticks=PATROL_TICKS,
    )


#==========================================================================================
# Print and plot depleted-node counts across rounds.

def _print_depleted_table(planners, summary, map_name: str) -> None:
    print("\n=== Depleted node count by round ===")
    header = ["Round"] + [name for _, name in planners]
    rows = []
    series = {name: [] for _, name in planners}
    for r in range(ROUNDS):
        row = [str(r + 1)]
        for _, name in planners:
            val = int(summary[name][r]["depleted_count"])
            row.append(str(val))
            series[name].append(val)
        rows.append(row)
    _print_table(header, rows)
    _plot_line_chart(
        series,
        "Depleted nodes by round",
        "Patrol",
        "Depleted nodes",
        f"depleted_nodes_{map_name}.png",
        tick_step=1,
        x_ticks=PATROL_TICKS,
    )


#==========================================================================================
# Print and plot charged-node counts across rounds.

def _print_charged_table(planners, summary, map_name: str) -> None:
    print("\n=== Charged node count by round ===")
    header = ["Round"] + [name for _, name in planners]
    rows = []
    series = {name: [] for _, name in planners}
    for r in range(ROUNDS):
        row = [str(r + 1)]
        for _, name in planners:
            val = int(summary[name][r]["charged_count"])
            row.append(str(val))
            series[name].append(val)
        rows.append(row)
    _print_table(header, rows)
    _plot_line_chart(
        series,
        "Charged nodes by round",
        "Patrol",
        "Charged nodes",
        f"charged_nodes_{map_name}.png",
        tick_step=1,
        x_ticks=PATROL_TICKS,
    )


#==========================================================================================
# Print and plot visited-node counts across rounds.

def _print_visit_table(planners, summary, map_name: str) -> None:
    print("\n=== Visited node count by round ===")
    header = ["Round"] + [name for _, name in planners]
    rows = []
    series = {name: [] for _, name in planners}
    for r in range(ROUNDS):
        row = [str(r + 1)]
        for _, name in planners:
            val = int(summary[name][r].get("visited_count", 0))
            row.append(str(val))
            series[name].append(val)
        rows.append(row)
    _print_table(header, rows)
    _plot_line_chart(
        series,
        "Visited nodes by round",
        "Patrol",
        "Visited MCUs",
        f"visited_nodes_{map_name}.png",
        tick_step=1,
        x_ticks=PATROL_TICKS,
        y_ticks=VISITED_Y_TICKS,
    )


#==========================================================================================
# Compute average metrics across all rounds for each planner.

def _compute_overall_averages(summary, planners) -> dict[str, dict[str, float]]:
    averages: dict[str, dict[str, float]] = {}
    for _, name in planners:
        entries = summary.get(name, [])
        n = len(entries) or 1
        total_pct = sum(item.get("charge_percent_total", 0.0) for item in entries)
        total_events = sum(item.get("charge_events", 0) for item in entries)
        averages[name] = {
            "energy/visit": sum(item.get("energy_per_visit", 0.0) for item in entries) / n,
            "depleted": sum(item.get("depleted_count", 0.0) for item in entries) / n,
            "visited": sum(item.get("visited_count", 0.0) for item in entries) / n,
            "charged": sum(item.get("charged_count", 0.0) for item in entries) / n,
            "charge % per event": total_pct / max(1, total_events),
            "flight distance": sum(item.get("flight_distance", 0.0) for item in entries) / n,
        }
    return averages


#==========================================================================================
# Print and export the average-round summary for one map.

def _print_overall_averages(planners, summary, map_name: str) -> None:
    print("\n=== Average across rounds ===")
    rows = []
    header = ["Metric"] + [name for _, name in planners]
    metrics = _compute_overall_averages(summary, planners)
    rows.append(["energy/visit"] + [f"{metrics[name]['energy/visit']:.1f}" for _, name in planners])
    rows.append(["depleted"] + [f"{metrics[name]['depleted']:.2f}" for _, name in planners])
    rows.append(["visited"] + [f"{metrics[name]['visited']:.2f}" for _, name in planners])
    rows.append(["charged"] + [f"{metrics[name]['charged']:.2f}" for _, name in planners])
    rows.append(["charge % per event"] + [f"{metrics[name]['charge % per event']:.2f}" for _, name in planners])
    rows.append(["flight distance"] + [f"{metrics[name]['flight distance']:.1f}" for _, name in planners])
    _print_table(header, rows)
    _table_to_png(header, rows, f"averages_{map_name}.png")


#==========================================================================================
# Print and export the average metrics aggregated across all maps.

def _print_aggregate_map_averages(planners, map_averages) -> None:
    if not map_averages:
        return
    print("\n=== Average across maps (average of per-map averages) ===")
    rows = []
    header = ["Metric"] + [name for _, name in planners]
    metrics = {
        "energy/visit": [],
        "depleted": [],
        "visited": [],
        "charged": [],
        "charge % per event": [],
        "flight distance": [],
    }
    for _, name in planners:
        per_map_vals = [avg[name] for avg in map_averages.values()]
        n = len(per_map_vals) or 1
        metrics["energy/visit"].append(sum(item["energy/visit"] for item in per_map_vals) / n)
        metrics["depleted"].append(sum(item["depleted"] for item in per_map_vals) / n)
        metrics["visited"].append(sum(item["visited"] for item in per_map_vals) / n)
        metrics["charged"].append(sum(item["charged"] for item in per_map_vals) / n)
        metrics["charge % per event"].append(sum(item["charge % per event"] for item in per_map_vals) / n)
        metrics["flight distance"].append(sum(item["flight distance"] for item in per_map_vals) / n)
    rows.append(["energy/visit"] + [f"{val:.1f}" for val in metrics["energy/visit"]])
    rows.append(["depleted"] + [f"{val:.2f}" for val in metrics["depleted"]])
    rows.append(["visited"] + [f"{val:.2f}" for val in metrics["visited"]])
    rows.append(["charged"] + [f"{val:.2f}" for val in metrics["charged"]])
    rows.append(["charge % per event"] + [f"{val:.2f}" for val in metrics["charge % per event"]])
    rows.append(["flight distance"] + [f"{val:.1f}" for val in metrics["flight distance"]])
    _print_table(header, rows)
    _table_to_png(header, rows, "averages_overall.png")


#==========================================================================================
# Print a plain-text table with aligned columns.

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


#==========================================================================================
# Render a simple table as a PNG image.

def _table_to_png(header: list[str], rows: list[list[str]], filename: str) -> None:
    font = ImageFont.load_default()
    padding_x = 8
    padding_y = 6
    widths = [len(col) for col in header]
    for row in rows:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], len(cell))
    col_px = [w * 7 + padding_x * 2 for w in widths]
    height = (len(rows) + 1) * (font.size + padding_y * 2) + padding_y
    width = sum(col_px) + len(col_px) + padding_x
    img = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(img)
    x = padding_x
    y = padding_y
    for i, col in enumerate(header):
        draw.text((x, y), col, fill="black", font=font)
        x += col_px[i] + 1
    y += font.size + padding_y
    draw.line((padding_x, y, width - padding_x, y), fill="black")
    y += padding_y
    for row in rows:
        x = padding_x
        for i, cell in enumerate(row):
            draw.text((x, y), cell, fill="black", font=font)
            x += col_px[i] + 1
        y += font.size + padding_y
    img.save(filename)


#==========================================================================================
# Render a line chart for one or more planner metric series.

def _plot_line_chart(
    series: dict[str, list[float]],
    title: str,
    x_label: str,
    y_label: str,
    filename: str,
    tick_step: float | None = None,
    x_tick_step: int | None = None,
    x_ticks: list[int] | None = None,
    y_ticks: list[float] | None = None,
) -> None:
    width, height = 960 + 2 * EXTRA_X_MARGIN, 640
    margin = 80 + EXTRA_X_MARGIN
    plot_top = margin + PLOT_TOP_PADDING
    plot_bottom = height - margin

    img = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(img)
    label_font = _load_font(max(12, int(ImageFont.load_default().size * PLOT_FONT_SCALE)))

    rounds = max((len(vals) for vals in series.values()), default=0)
    if rounds == 0:
        img.save(filename)
        return
    all_vals = [v for vals in series.values() for v in vals]
    v_min = 0.0
    v_max_raw = max(all_vals) if all_vals else 1.0
    if v_max_raw <= 0:
        v_max_raw = 1.0
    if y_ticks:
        ticks = [float(t) for t in y_ticks]
        v_min = min(ticks)
        v_max = max(ticks)
    else:
        if tick_step is None:
            tick_step = max(1.0, v_max_raw / 5)
        v_max_raw = v_max_raw * Y_AXIS_HEADROOM
        v_max = max(tick_step, math.ceil(v_max_raw / tick_step) * tick_step)
        ticks = []
        tick = v_min
        while tick <= v_max + 1e-6:
            ticks.append(tick)
            tick += tick_step
    colors = ["#3366cc", "#dc3912", "#ff9900", "#109618", "#990099", "#0099c6"]
    draw.line((margin, plot_top, margin, plot_bottom), fill="black")
    draw.line((margin, plot_bottom, width - margin, plot_bottom), fill="black")
    for t in ticks:
        y = plot_bottom - ((t - v_min) / (v_max - v_min)) * (plot_bottom - plot_top)
        draw.line((margin, y, width - margin, y), fill="#e0e0e0")
        label = f"{t:.0f}"
        draw.text((10, y - label_font.size / 2), label, fill="black", font=label_font)
    if x_ticks:
        for tick in x_ticks:
            if tick < 0 or tick > rounds:
                continue
            x = margin + (tick / max(1, rounds)) * (width - 2 * margin)
            draw.line((x, plot_bottom, x, plot_bottom + 5), fill="black")
            draw.text((x - 8, plot_bottom + 12), str(tick), fill="black", font=label_font)
    else:
        x_step = x_tick_step or 1
        for r in range(rounds):
            if (r + 1) % x_step != 0 and r != rounds - 1:
                continue
            x = margin + (r / max(1, rounds - 1)) * (width - 2 * margin)
            draw.line((x, plot_bottom, x, plot_bottom + 5), fill="black")
            draw.text((x - 8, plot_bottom + 12), str(r + 1), fill="black", font=label_font)
    for idx, (name, vals) in enumerate(series.items()):
        color = colors[idx % len(colors)]
        points = []
        for r, val in enumerate(vals):
            x = margin + (r / max(1, rounds - 1)) * (width - 2 * margin)
            y_norm = (val - v_min) / (v_max - v_min) if v_max > v_min else 0.0
            y = plot_bottom - y_norm * (plot_bottom - plot_top)
            points.append((x, y))
        if len(points) >= 2:
            draw.line(points, fill=color, width=3)
        for x, y in points:
            draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=color, outline=color)
    legend_x = width - margin - 140
    legend_y = margin - 70
    legend_step = max(18, int(18 * LEGEND_SPACING_SCALE))
    for idx, name in enumerate(series.keys()):
        color = colors[idx % len(colors)]
        y = legend_y + idx * legend_step
        draw.rectangle((legend_x, y, legend_x + 12, y + 12), fill=color)
        draw.text((legend_x + 16, y + 6), name, fill="black", font=label_font, anchor="lm")
    draw.text((width / 2, plot_bottom + 80), x_label, fill="black", font=label_font, anchor="mm")
    draw.text((margin + 70, margin / 2), y_label, fill="black", font=label_font, anchor="mm")
    img.save(filename)


#==========================================================================================
# Render a grouped bar chart for one or more planner metric series.

def _plot_bar_chart(series: dict[str, list[float]], title: str, x_label: str, y_label: str, filename: str) -> None:
    width, height = 960 + 2 * EXTRA_X_MARGIN, 640
    margin = 80 + EXTRA_X_MARGIN
    img = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(img)
    font = _load_font(max(12, int(ImageFont.load_default().size * PLOT_FONT_SCALE)))
    rounds = max((len(vals) for vals in series.values()), default=0)
    if rounds == 0:
        img.save(filename)
        return
    all_vals = [v for vals in series.values() for v in vals]
    v_max = max(all_vals) if all_vals else 1.0
    if v_max <= 0:
        v_max = 1.0
    colors = ["#3366cc", "#dc3912", "#ff9900", "#109618", "#990099", "#0099c6"]
    draw.line((margin, margin, margin, height - margin), fill="black")
    draw.line((margin, height - margin, width - margin, height - margin), fill="black")
    for i in range(6):
        y = height - margin - (i / 5) * (height - 2 * margin)
        draw.line((margin, y, width - margin, y), fill="#e0e0e0")
        label = f"{(v_max * i / 5):.0f}"
        draw.text((10, y - font.size / 2), label, fill="black", font=font)
    group_width = (width - 2 * margin) / rounds
    bar_width = group_width / max(1, len(series))
    for r in range(rounds):
        x_start = margin + r * group_width
        for idx, (name, vals) in enumerate(series.items()):
            color = colors[idx % len(colors)]
            val = vals[r] if r < len(vals) else 0.0
            x0 = x_start + idx * bar_width + bar_width * 0.1
            x1 = x0 + bar_width * 0.8
            y1 = height - margin
            y0 = y1 - (val / v_max) * (height - 2 * margin)
            draw.rectangle((x0, y0, x1, y1), fill=color, outline=color)
    for r in range(rounds):
        x = margin + r * group_width + group_width / 2
        draw.text((x - 5, height - margin + 8), str(r + 1), fill="black", font=font)
    legend_x = width - margin + 10
    legend_y = margin
    legend_step = max(18, int(18 * LEGEND_SPACING_SCALE))
    for idx, name in enumerate(series.keys()):
        color = colors[idx % len(colors)]
        y = legend_y + idx * legend_step
        draw.rectangle((legend_x, y, legend_x + 12, y + 12), fill=color)
        draw.text((legend_x + 16, y + 6), name, fill="black", font=font, anchor="lm")
    draw.text((width / 2, height - margin + 30), x_label, fill="black", font=font)
    draw.text((10, margin - 20), y_label, fill="black", font=font)
    img.save(filename)


#==========================================================================================
# Recompute route metrics with the shared simulator when needed.

def _ensure_metrics(result, problem: ProblemInstance):
    charge_nodes = set(result.metadata.get("charged_nodes", []))
    charge_target = result.metadata.get("charge_target", config.ENERGY.charge_target)
    sim_instance = problem.clone()
    sim = simulate_route(sim_instance, result.route, charge_nodes, charge_target=charge_target)
    if sim.feasible:
        result.metadata["flight_energy"] = sim.flight_energy
        result.metadata["charging_energy"] = sim.charging_energy
        result.metadata["takeoff_landing_energy"] = sim.takeoff_landing_energy
        result.metadata["flight_distance"] = sim.flight_distance
        result.metadata["charge_percent_total"] = sim.charge_percent_total
        result.metadata["charge_events"] = sim.charge_events
        result.metadata["final_instance"] = sim.instance
        result.total_energy = sim.total_energy
        result.total_time = sim.total_time
        result.visited = list(sim.visited)
        return result, sim.instance
    final_instance = result.metadata.get("final_instance", problem)
    return result, final_instance


#==========================================================================================
# Split average energy into horizontal flight, takeoff-landing, and charging parts.

def _energy_breakdown(series: dict[str, list[dict[str, float]]]) -> dict[str, dict[str, float]]:
    breakdown: dict[str, dict[str, float]] = {}
    for name, entries in series.items():
        n = len(entries) or 1
        flight = sum(e.get("flight_energy", 0.0) for e in entries) / n
        tl = sum(e.get("takeoff_landing_energy", 0.0) for e in entries) / n
        charge = sum(e.get("charging_energy", 0.0) for e in entries) / n
        horizontal = max(0.0, flight - tl)
        breakdown[name] = {"horizontal": horizontal, "takeoff_landing": tl, "charging": charge}
    return breakdown

#==========================================================================================
# Render the average energy breakdown per planner as a grouped bar chart.

def _plot_energy_breakdown(summary, map_name: str) -> None:
    breakdown = _energy_breakdown(summary)
    methods = list(breakdown.keys())
    width, height = 960 + 2 * EXTRA_X_MARGIN, 640
    margin = 100 + EXTRA_X_MARGIN
    img = Image.new("RGB", (width, height), "white")
    draw = ImageDraw.Draw(img)
    label_font = _load_font(max(12, int(ImageFont.load_default().size * PLOT_FONT_SCALE)))
    colors = {"horizontal": "#3366cc", "takeoff_landing": "#ff9900", "charging": "#109618"}
    max_val = max(
        (max(vals.values()) for vals in breakdown.values()),
        default=1.0,
    )
    if max_val <= 0:
        max_val = 1.0
    step = 25000
    max_val = max(step, (int(max_val / step) + 1) * step)
    bar_group_width = (width - 2 * margin) / max(1, len(methods))
    bar_width = bar_group_width * 0.15
    bar_gap = bar_group_width * 0.20
    group_used_width = 3 * bar_width + 2 * bar_gap
    y_base = height - margin
    for idx, method in enumerate(methods):
        x_start = margin + idx * bar_group_width
        group_left = x_start + (bar_group_width - group_used_width) / 2
        for j, key in enumerate(["horizontal", "takeoff_landing", "charging"]):
            val = breakdown[method][key]
            x0 = group_left + j * (bar_width + bar_gap)
            x1 = x0 + bar_width
            y1 = y_base
            y0 = y_base - (val / max_val) * (height - 2 * margin)
            draw.rectangle((x0, y0, x1, y1), fill=colors[key], outline=colors[key])
            draw.text((x0 + (x1 - x0) / 2, y0 - 8), f"{val:.0f}", fill="black", font=label_font, anchor="mb")
    for idx, method in enumerate(methods):
        x = margin + idx * bar_group_width + bar_group_width / 2
        draw.text((x, y_base + 12), method, fill="black", font=label_font, anchor="mt")
    draw.line((margin, margin, margin, y_base), fill="black")
    draw.line((margin, y_base, width - margin, y_base), fill="black")
    ticks = list(range(0, int(max_val) + 1, step))
    for t in ticks:
        y = y_base - (t / max_val) * (height - 2 * margin)
        draw.line((margin, y, width - margin, y), fill="#e0e0e0")
        draw.text((margin - 12, y), f"{t:.0f}", fill="black", font=label_font, anchor="rm")
    lx = width - margin - 130
    ly = margin - 90
    legend_step = max(22, int(22 * LEGEND_SPACING_SCALE))
    legend_items = [
        ("Horizontal flight", "horizontal"),
        ("Takeoff&Landing", "takeoff_landing"),
        ("Charging", "charging"),
    ]
    for j, (label, key) in enumerate(legend_items):
        y = ly + j * legend_step
        draw.rectangle((lx, y, lx + 14, y + 14), fill=colors[key], outline="#222")
        draw.text((lx + 20, y + 7), label, fill="black", font=label_font, anchor="lm")
    draw.text((width / 2, height - margin + 80), "Methods", fill="black", font=label_font, anchor="mm")
    draw.text((margin, margin / 2), "Energy(Joule)", fill="black", font=label_font, anchor="mm")
    img.save(f"energy_breakdown_{map_name}.png")


if __name__ == "__main__":
    main()
