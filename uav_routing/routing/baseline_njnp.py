# This file defines the nearest-neighbor baseline with simple charging behavior.
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

from .. import config
from ..energy import energy_for_charging, flight_energy_between, takeoff_energy, landing_energy
from ..models import MCUNode, ProblemInstance, euclidean
from ..sim.simulator import HOME, simulate_route
from . import PlannerResult


@dataclass
class NJNPPlanner:
    problem: ProblemInstance
    charge_threshold: float = config.THRESHOLDS.charging_threshold * 100.0
    charge_target: float = 100.0

    #======================================================================================
    # Build a greedy nearest-neighbor route and charge nodes that fall below threshold.

    def plan(self) -> PlannerResult:
        instance = self.problem.clone()
        visited: List[str] = []
        remaining = set(instance.mcus.keys())
        charged: set[str] = set()
        charge_plan: set[str] = set()
        route: List[str] = []
        current = HOME
        current_pos = instance.uav.pos
        remaining_energy = instance.uav.remaining_energy
        while remaining:
            next_node, dist = self._closest_node(current_pos, remaining, instance)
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
                "planner": "njnp",
                "charged_nodes": sorted(charge_plan),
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
    # Find the closest remaining MCU from the current UAV position.

    def _closest_node(
        self,
        current_pos: Tuple[float, float],
        remaining: set[str],
        instance: ProblemInstance,
    ) -> Tuple[MCUNode | None, float]:
        best: Tuple[MCUNode | None, float] = (None, float("inf"))
        for name in sorted(remaining):
            node = instance.mcus[name]
            dist = euclidean(current_pos, node.coords)
            if dist < best[1]:
                best = (node, dist)
        return best


__all__ = ["NJNPPlanner"]
