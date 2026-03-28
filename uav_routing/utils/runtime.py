# This file provides shared runtime helpers for multi-round planner scripts.
from __future__ import annotations

from typing import Iterable

from .. import config
from ..models import ProblemInstance, UAVState

MAP_CHOICES = ("map1", "map2", "map3", "all")
MAP_LABELS = (
    ("map1", config.DEFAULT_MCUS),
    ("map2", config.DEFAULT_MCUS_2),
    ("map3", config.DEFAULT_MCUS_3),
)


#==========================================================================================
# Select one map or all maps from the predefined map set.

def select_maps(choice: str):
    if choice == "all":
        return list(MAP_LABELS)
    return [item for item in MAP_LABELS if item[0] == choice]


#==========================================================================================
# Prompt the user to choose which map set to run.

def prompt_map_choice(default: str = "all") -> str:
    print("要執行哪個 map？")
    for idx, name in enumerate(MAP_CHOICES, start=1):
        print(f"{idx}) {name}")
    lookup = {str(idx): name for idx, name in enumerate(MAP_CHOICES, start=1)}
    lookup.update({name: name for name in MAP_CHOICES})
    while True:
        try:
            answer = input("請輸入選項 (1-4 或 map1/map2/map3/all): ").strip().lower()
        except EOFError:
            return default
        choice = lookup.get(answer)
        if choice is not None:
            return choice
        print("輸入無效，請重新輸入。")


#==========================================================================================
# Prompt the user for a positive integer value.

def prompt_positive_int(prompt: str, default: int) -> int:
    while True:
        try:
            answer = input(prompt).strip()
        except EOFError:
            return default
        try:
            value = int(answer)
        except ValueError:
            print("輸入無效，請輸入正整數。")
            continue
        if value <= 0:
            print("輸入無效，請輸入大於 0 的整數。")
            continue
        return value


#==========================================================================================
# Prompt the user for a percentage and return it as a ratio.

def prompt_percentage(prompt: str, default: float) -> float:
    while True:
        try:
            answer = input(prompt).strip()
        except EOFError:
            return default
        try:
            threshold_percent = float(answer)
        except ValueError:
            print("輸入無效，請輸入 0 到 100 的數字。")
            continue
        if not 0 <= threshold_percent <= 100:
            print("輸入無效，請輸入 0 到 100 的數字。")
            continue
        return threshold_percent / 100.0


#==========================================================================================
# Format a route and mark any charged nodes with an asterisk.

def format_route(route: Iterable[str], charged_nodes: Iterable[str]) -> tuple[str, bool]:
    charged = set(charged_nodes)
    decorated = [f"{node}*" if node in charged else node for node in route]
    return " -> ".join(decorated), bool(charged)


#==========================================================================================
# Format a duration in seconds into a short human-readable string.

def format_duration(seconds: float | None) -> str:
    if seconds is None:
        return "-"
    total = int(round(seconds))
    hours, rem = divmod(total, 3600)
    minutes, secs = divmod(rem, 60)
    parts = []
    if hours:
        parts.append(f"{hours}h")
    if minutes or hours:
        parts.append(f"{minutes}m")
    parts.append(f"{secs}s")
    return " ".join(parts)


#==========================================================================================
# Split MCU nodes into charging and next-charging sets.

def classify_nodes(problem: ProblemInstance) -> tuple[set[str], set[str]]:
    charging = set()
    next_set = set()
    for name, node in problem.mcus.items():
        if node.battery_capacity < config.THRESHOLDS.charging_threshold * 100.0:
            charging.add(name)
        elif node.battery_capacity < config.THRESHOLDS.next_charging_threshold * 100.0:
            next_set.add(name)
    return charging, next_set


#==========================================================================================
# Reset the UAV state while preserving the elapsed global time.

def reset_uav(problem: ProblemInstance) -> None:
    problem.uav = UAVState(
        pos=config.UAV_DEFAULTS.home_position,
        remaining_energy=config.UAV_DEFAULTS.initial_energy,
        time=problem.uav.time,
    )


#==========================================================================================
# Prepare the problem state for the next round after simulation.

def prepare_next_round(problem: ProblemInstance) -> None:
    problem.uav.pos = config.UAV_DEFAULTS.home_position
    problem.uav.remaining_energy = config.UAV_DEFAULTS.initial_energy
    problem.uav.path.clear()


#==========================================================================================
# Advance the global problem time and drain MCU batteries accordingly.

def advance_problem_time(problem: ProblemInstance, seconds: float) -> None:
    problem.uav.time += seconds
    for node in problem.mcus.values():
        node.consume(node.last_update_time + seconds)


#==========================================================================================
# Return the MCU nodes that would be depleted after an additional rest period.

def depleted_nodes(problem: ProblemInstance, rest_seconds: float) -> list[str]:
    return [
        name
        for name, node in problem.mcus.items()
        if node.battery_capacity - node.consumption_rate * rest_seconds * 100.0 <= 0.0
    ]


__all__ = [
    "advance_problem_time",
    "classify_nodes",
    "depleted_nodes",
    "format_duration",
    "format_route",
    "prepare_next_round",
    "prompt_map_choice",
    "prompt_percentage",
    "prompt_positive_int",
    "reset_uav",
    "select_maps",
]
