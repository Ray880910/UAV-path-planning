# This file defines the baseline planner that only guarantees service for the charging set.
from __future__ import annotations

from . import PlannerResult
from .ourmethod import OurMethodPlanner, HOME


class BasicChargingPlanner(OurMethodPlanner):
    #===============================================================================
    # Build a baseline route that serves the charging set first, then uses leftover
    # budget for relay insertion and limited expansion.

    def plan(self) -> PlannerResult:
        charging, next_nodes, remaining = self._build_priority_sets()
        remaining_pool = list(next_nodes) + list(remaining)
        self._ensure_eval()
        self._construct_core_path(charging)
        self._adjust_charge_target_if_needed()
        self._build_relay_catalog()
        self._insert_relays()
        self._use_remaining_budget(remaining_pool)
        self._insert_relays()
        self._improve_with_three_opt()
        self._prune_for_budget()
        self._build_relay_catalog()
        self._insert_relays()
        self._force_relay_pass()
        final = self._evaluate(self.route)
        trimmed_route = [node for node in self.route[1:] if node != HOME]
        return PlannerResult(
            route=trimmed_route,
            total_energy=final.total_energy,
            total_time=final.total_time,
            visited=list(final.visited),
            metadata={
                "planner": "basic_charging",
                "remaining_energy": final.remaining_energy,
                "route_length": len(trimmed_route),
                "charged_nodes": sorted(self.charge_nodes),
                "charge_target": self._charge_target,
                "action_log": self._action_log,
                "relay_catalog": self._serialize_relay_catalog(),
                "n_safe": self._n_safe,
                "n_max": self._n_max,
                "flight_energy": final.flight_energy,
                "takeoff_landing_energy": final.takeoff_landing_energy,
                "charging_energy": final.charging_energy,
                "flight_time": final.flight_time,
                "charging_time": final.charging_time,
                "flight_distance": final.flight_distance,
                "charge_percent_total": final.charge_percent_total,
                "charge_events": final.charge_events,
                "final_instance": final.instance,
            },
        )

    #===============================================================================
    # Try one greedy relay insertion per edge, even when it slightly increases
    # energy, to catch otherwise-missed beneficial detours.

    def _force_relay_pass(self) -> None:
        changed = False
        for i in range(len(self.route) - 1):
            a, b = self.route[i], self.route[i + 1]
            candidates = self._relay_catalog.get((a, b), [])
            if not candidates:
                continue
            for candidate in candidates:
                relay = candidate["relay"]
                if relay in self.route:
                    continue
                tentative = self.route[: i + 1] + [relay] + self.route[i + 1 :]
                result = self._evaluate(tentative)
                if not result.feasible:
                    continue
                previous = list(self.route)
                self.route = tentative
                self._current_eval = result
                self._log_action(
                    "relay_force",
                    relay,
                    previous,
                    tentative,
                    f"force relay on {a}->{b}",
                    total_energy=result.total_energy,
                    flight_energy=result.flight_energy,
                    charging_energy=result.charging_energy,
                )
                changed = True
                break
        if changed:
            self._build_relay_catalog()


__all__ = ["BasicChargingPlanner"]
