# This file defines the virtual-distance baseline for MCU visit selection.
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

from .. import config
from ..energy import energy_for_charging, flight_energy_between, takeoff_energy, landing_energy
from ..models import MCUNode, ProblemInstance, euclidean
from ..sim.simulator import HOME, simulate_route
from . import PlannerResult


@dataclass
class VirtualDistancePlanner:
    problem: ProblemInstance
    alpha: float = 0.5
    beta: float = 0.5
    charge_threshold: float = config.THRESHOLDS.charging_threshold * 100.0
    charge_target: float = 100.0

    #======================================================================================
    # Build a route by repeatedly selecting the MCU with the best virtual-distance score.

    def plan(self) -> PlannerResult:
        instance = self.problem.clone()
        visited: List[str] = []
        charged: set[str] = set()
        charge_plan: set[str] = set()
        remaining = set(instance.mcus.keys())
        route: List[str] = []
        current = HOME
        current_pos = instance.uav.pos
        remaining_energy = instance.uav.remaining_energy
        while remaining:
            next_node, dist = self._best_node(current_pos, remaining, instance)
            if next_node is None:
                break
            start_is_charging = current == HOME or current in charged
            will_charge = next_node.battery_capacity <= self.charge_threshold
            flight_energy, travel_time = flight_energy_between(dist, start_is_charging, will_charge)
            back_energy, _ = flight_energy_between(
                euclidean(next_node.coords, config.UAV_DEFAULTS.home_position),
                will_charge,
                True,
            )
            charge_energy = 0.0
            charge_time = 0.0
            if will_charge:
                delta = max(0.0, min(self.charge_target, 100.0) - next_node.battery_capacity)
                charge_energy = energy_for_charging(delta)
                charge_time = (delta / 100.0) * config.ENERGY.charging_full_time
            if remaining_energy < flight_energy + charge_energy + back_energy + landing_energy():
                break
            remaining_energy -= flight_energy + charge_energy
            current_pos = next_node.coords
            visited.append(next_node.name)
            route.append(next_node.name)
            remaining.remove(next_node.name)
            current = next_node.name
            if will_charge:
                charged.add(next_node.name)
                charge_plan.add(next_node.name)
        sim = simulate_route(
            instance.clone(),
            route,
            charge_plan,
            charge_target=self.charge_target,
        )
        return PlannerResult(
            route=route,
            total_energy=sim.total_energy,
            total_time=sim.total_time,
            visited=list(sim.visited),
            metadata={
                "planner": "virtual_distance",
                "charged_nodes": sorted(charge_plan),
                "alpha": self.alpha,
                "beta": self.beta,
                "charge_target": self.charge_target,
                "flight_energy": sim.flight_energy,
                "takeoff_landing_energy": sim.takeoff_landing_energy,
                "charging_energy": sim.charging_energy,
                "flight_distance": sim.flight_distance,
                "charge_percent_total": sim.charge_percent_total,
                "charge_events": sim.charge_events,
                "final_instance": sim.instance,
            },
        )

    #======================================================================================
    # Select the remaining MCU with the best normalized distance-battery score.

    def _best_node(
        self,
        current_pos: Tuple[float, float],
        remaining: set[str],
        instance: ProblemInstance,
    ) -> Tuple[MCUNode | None, float]:
        best_node: MCUNode | None = None
        best_score = float("inf")
        best_dist = 0.0
        ordered = sorted(remaining)
        dists = [
            euclidean(current_pos, instance.mcus[name].coords)
            for name in ordered
        ]
        max_dist = max(dists) if dists else 1.0
        if max_dist <= 0:
            max_dist = 1.0
        for name in ordered:
            node = instance.mcus[name]
            dist = euclidean(current_pos, node.coords)
            dist_norm = dist / max_dist
            battery_norm = node.battery_capacity / 100.0
            score = self.alpha * dist_norm + self.beta * battery_norm
            if score < best_score:
                best_score = score
                best_node = node
                best_dist = dist
        return best_node, best_dist


__all__ = ["VirtualDistancePlanner"]
