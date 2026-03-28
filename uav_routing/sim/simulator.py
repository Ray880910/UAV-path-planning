# This file simulates UAV routes using the shared energy and charging rules.
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, List, Sequence, Set

from .. import config
from ..energy import energy_for_charging, flight_energy_between, landing_energy
from ..models import ProblemInstance, UAVState, euclidean

HOME = "HOME"


@dataclass
class SimulationResult:
    feasible: bool
    total_energy: float
    total_time: float
    visited: List[str]
    remaining_energy: float
    instance: ProblemInstance
    flight_energy: float = field(default=0.0)
    takeoff_landing_energy: float = field(default=0.0)
    charging_energy: float = field(default=0.0)
    flight_time: float = field(default=0.0)
    charging_time: float = field(default=0.0)
    flight_distance: float = field(default=0.0)
    charge_percent_total: float = field(default=0.0)
    charge_events: int = field(default=0)


#==========================================================================================
# Simulate a full UAV route and return the resulting energy, time, and MCU states.

def simulate_route(
    problem: ProblemInstance,
    route: Sequence[str],
    charge_nodes: Iterable[str] | None = None,
    charge_target: float | None = None,
) -> SimulationResult:
    instance = problem.clone()
    uav = instance.uav
    visited: List[str] = []
    charge_set: Set[str] = set(charge_nodes or [])
    flight_energy = 0.0
    takeoff_landing_energy = 0.0
    charging_energy = 0.0
    flight_time_total = 0.0
    charging_time_total = 0.0
    flight_distance_total = 0.0
    charge_percent_total = 0.0
    charge_events = 0
    prev = HOME
    uav.time += config.ENERGY.takeoff_time
    flight_time_total += config.ENERGY.takeoff_time
    for node_name in route:
        coords_from = _coords_for(prev, instance)
        coords_to = _coords_for(node_name, instance)
        dist = euclidean(coords_from, coords_to)
        start_is_charging = prev == HOME or prev in charge_set
        end_is_charging = node_name in charge_set
        leg_energy, travel_time = flight_energy_between(dist, start_is_charging, end_is_charging)
        if start_is_charging:
            takeoff_landing_energy += config.ENERGY.takeoff_energy
        if end_is_charging:
            takeoff_landing_energy += config.ENERGY.landing_energy
        if not _spend(uav, leg_energy):
            return SimulationResult(False, 0.0, 0.0, visited, uav.remaining_energy, instance)
        uav.move_to(coords_to, travel_time)
        flight_energy += leg_energy
        flight_time_total += travel_time
        flight_distance_total += dist
        for mcu in instance.mcus.values():
            mcu.consume(uav.time)
        if node_name != HOME:
            visited.append(node_name)
            if node_name in charge_set:
                node = instance.mcus[node_name]
                target = charge_target if charge_target is not None else config.ENERGY.charge_target
                delta = max(0.0, min(target, 100.0) - node.battery_capacity)
                charge_percent_total += delta
                charge_energy = energy_for_charging(delta)
                if not _spend(uav, charge_energy):
                    return SimulationResult(False, 0.0, 0.0, visited, uav.remaining_energy, instance)
                node.battery_capacity = min(100.0, node.battery_capacity + delta)
                charging_energy += charge_energy
                charge_time = (delta / 100.0) * config.ENERGY.charging_full_time
                uav.time += charge_time
                charging_time_total += charge_time
                charge_events += 1
                uav.time += config.ENERGY.landing_time + config.ENERGY.takeoff_time
                flight_time_total += config.ENERGY.landing_time + config.ENERGY.takeoff_time
        prev = node_name
    landing_cost = landing_energy()
    if not _spend(uav, landing_cost):
        return SimulationResult(False, 0.0, 0.0, visited, uav.remaining_energy, instance)
    uav.time += config.ENERGY.landing_time
    flight_energy += landing_cost
    flight_time_total += config.ENERGY.landing_time
    total_energy = config.UAV_DEFAULTS.initial_energy - uav.remaining_energy
    return SimulationResult(
        feasible=True,
        total_energy=total_energy,
        total_time=uav.time,
        visited=visited,
        remaining_energy=uav.remaining_energy,
        instance=instance,
        flight_energy=flight_energy,
        takeoff_landing_energy=takeoff_landing_energy,
        charging_energy=charging_energy,
        flight_time=flight_time_total,
        charging_time=charging_time_total,
        flight_distance=flight_distance_total,
        charge_percent_total=charge_percent_total,
        charge_events=charge_events,
    )


#==========================================================================================
# Resolve coordinates for HOME or a named MCU.

def _coords_for(name: str, instance: ProblemInstance) -> tuple[float, float]:
    return config.UAV_DEFAULTS.home_position if name == HOME else instance.mcus[name].coords


#==========================================================================================
# Spend UAV energy and report whether the spend was feasible.

def _spend(uav: UAVState, amount: float) -> bool:
    if amount <= 0:
        return True
    try:
        uav.expend(amount)
    except RuntimeError:
        return False
    return True


__all__ = ["SimulationResult", "simulate_route", "HOME"]
