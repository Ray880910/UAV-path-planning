# This file implements the ECRACA algorithm charging planner.
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, List, Sequence, Tuple

from .. import config
from ..energy import energy_for_charging, flight_energy_between
from ..models import MCUNode, ProblemInstance, euclidean
from ..sim.simulator import HOME, SimulationResult, simulate_route
from . import PlannerResult
from .three_opt import three_opt


@dataclass
class InsertionCandidate:
    node: str
    route: List[str]
    result: SimulationResult
    delta: float


@dataclass
class RelayCandidate:
    route: List[str]
    result: SimulationResult
    edge: Tuple[str, str]
    relay: str
    delta: float
    actual_delta: float


@dataclass
class PruneCandidate:
    route: List[str]
    node: str
    energy: float


@dataclass
class OurMethodPlanner:
    problem: ProblemInstance

    #======================================================================================
    # Initialize planner state, cached evaluations, and derived charging capacity limits.

    def __post_init__(self) -> None:
        self.route: List[str] = [HOME, HOME]
        self.charge_nodes: set[str] = set()
        self._current_eval: SimulationResult | None = None
        self._action_log: List[Dict[str, object]] = []
        self._relay_catalog: Dict[Tuple[str, str], List[Dict[str, float]]] = {}
        self._n_safe = self._compute_n_safe()
        self._n_max = self._compute_n_max()
        self._t_max = self._compute_t_max()
        self._charge_target = config.ENERGY.charge_target

    #======================================================================================
    # Build the final plan using charging, relay, expansion, and pruning stages.

    def plan(self) -> PlannerResult:
        charging, next_charging, remaining = self._build_priority_sets()
        self._ensure_eval()
        selected_next, deferred_next = self._select_next_charging(next_charging, charging)
        self._construct_core_path(charging)
        self._adjust_charge_target_if_needed()
        self._insert_low_battery_nodes(selected_next)
        self._build_relay_catalog()
        remaining_pool = list(deferred_next) + list(remaining)
        self._iterative_expand(remaining_pool)
        self._prune_for_budget()
        final = self._evaluate(self.route)
        trimmed_route = [node for node in self.route[1:] if node != HOME]
        return PlannerResult(
            route=trimmed_route,
            total_energy=final.total_energy,
            total_time=final.total_time,
            visited=list(final.visited),
            metadata={
                "planner": "our_method",
                "remaining_energy": final.remaining_energy,
                "route_length": len(trimmed_route),
                "charged_nodes": sorted(self.charge_nodes),
                "charge_target": self._charge_target,
                "action_log": self._action_log,
                "relay_catalog": self._serialize_relay_catalog(),
                "n_safe": self._n_safe,
                "n_max": self._n_max,
                "t_max": self._t_max,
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

    #======================================================================================
    # Split MCU nodes into charging, next-charging, and remaining priority groups.

    def _build_priority_sets(self) -> tuple[List[MCUNode], List[MCUNode], List[MCUNode]]:
        nodes = sorted(self.problem.mcus.values(), key=lambda n: n.battery_capacity)
        charging: List[MCUNode] = []
        next_charging: List[MCUNode] = []
        remaining: List[MCUNode] = []
        horizon = 8 * 3600.0 + self._t_max
        for node in nodes:
            if node.battery_capacity < config.THRESHOLDS.charging_threshold * 100.0:
                charging.append(node)
            else:
                projected = node.battery_capacity - node.consumption_rate * horizon * 100.0
                if projected < config.THRESHOLDS.charging_threshold * 100.0:
                    next_charging.append(node)
                else:
                    remaining.append(node)
        return charging, next_charging, remaining

    #======================================================================================
    # Build the core route that services the immediate charging set.

    def _construct_core_path(self, charging_nodes: Sequence[MCUNode]) -> None:
        pending = {node.name: node for node in charging_nodes}
        while pending:
            current = self.route[-2]
            next_name = self._closest(current, pending.values())
            idx = len(self.route) - 1
            tentative = self.route[:idx] + [next_name] + self.route[idx:]
            result = self._evaluate(tentative, extra_charge={next_name}, ignore_budget=True)
            pending.pop(next_name, None)
            previous = list(self.route)
            self.route = tentative
            self.charge_nodes.add(next_name)
            self._current_eval = result
            total_energy = result.flight_energy + result.charging_energy
            self._log_action(
                "charging_set",
                next_name,
                previous,
                tentative,
                "extend core charging path",
                total_energy=total_energy,
                flight_energy=result.flight_energy,
                charging_energy=result.charging_energy,
            )

    #======================================================================================
    # Insert selected low-battery nodes at the least expensive route positions.

    def _insert_low_battery_nodes(self, nodes: Sequence[MCUNode]) -> None:
        pending = list(nodes)
        while pending:
            if not (len(pending) > len(self.charge_nodes) and len(pending) > self._n_safe):
                break
            base_energy = self._current_eval.total_energy
            best: InsertionCandidate | None = None
            for node in list(pending):
                if node.name in self.route:
                    pending.remove(node)
                    continue
                charge_bonus = {node.name}
                for idx in range(1, len(self.route)):
                    tentative = self.route[:idx] + [node.name] + self.route[idx:]
                    result = self._evaluate(tentative, extra_charge=charge_bonus)
                    if not result.feasible:
                        continue
                    delta = result.total_energy - base_energy
                    if best is None or delta < best.delta - 1e-6:
                        best = InsertionCandidate(
                            node=node.name,
                            route=tentative,
                            result=result,
                            delta=delta,
                        )
            if not best:
                break
            previous = list(self.route)
            self.route = best.route
            self._current_eval = best.result
            chosen = best.node
            self.charge_nodes.add(chosen)
            pending = [n for n in pending if n.name != chosen]
            self._log_action(
                "next_charging_set",
                chosen,
                previous,
                self.route,
                "best insertion (min flight delta)",
                total_energy=self._current_eval.total_energy,
                flight_energy=self._current_eval.flight_energy,
                charging_energy=self._current_eval.charging_energy,
            )
        self._adjust_charge_target_if_needed()

    #======================================================================================
    # Greedily insert relay nodes that reduce route energy.

    def _insert_relays(self) -> bool:
        if not self._relay_catalog:
            return False
        added = False
        while True:
            base_energy = self._current_eval.total_energy
            best_candidate: RelayCandidate | None = None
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
                    entry = RelayCandidate(
                        route=tentative,
                        result=result,
                        edge=(a, b),
                        relay=relay,
                        delta=candidate["delta"],
                        actual_delta=result.total_energy - base_energy,
                    )
                    if best_candidate is None or candidate["delta"] + 1e-6 < best_candidate.delta:
                        best_candidate = entry
                    break
            if not best_candidate:
                break
            previous = list(self.route)
            self.route = best_candidate.route
            self._current_eval = best_candidate.result
            edge = best_candidate.edge
            delta = best_candidate.delta
            actual = best_candidate.actual_delta
            note = f"relay for {edge[0]}->{edge[1]} (ΔE={delta:.1f})"
            self._log_action(
                "relay",
                best_candidate.relay,
                previous,
                self.route,
                note,
                details={"edge": edge, "delta": delta, "actual_delta": actual},
                total_energy=self._current_eval.total_energy,
                flight_energy=self._current_eval.flight_energy,
                charging_energy=self._current_eval.charging_energy,
            )
            added = True
        return added

    #======================================================================================
    # Insert non-charging nodes while there is still enough remaining budget.

    def _use_remaining_budget(self, pool: Sequence[MCUNode]) -> bool:
        remaining = [node for node in pool if node.name not in self.route]
        changed = False
        while True:
            made_progress = False
            for node in list(remaining):
                if self._try_best_insertion(node.name, needs_charge=False, phase="remaining_nodes"):
                    remaining.remove(node)
                    made_progress = True
                    changed = True
                    break
            if not made_progress:
                break
        return changed

    #======================================================================================
    # Apply one 3-opt improvement pass to the current route when beneficial.

    def _improve_with_three_opt(self) -> bool:
        inner = self.route[1:-1]
        if len(inner) < 4:
            return False
        base_eval = self._current_eval
        candidate_inner = three_opt(inner, self._eval_inner)
        candidate_route = [HOME] + candidate_inner + [HOME]
        result = self._evaluate(candidate_route)
        if result.feasible and result.total_energy + 1e-6 < base_eval.total_energy:
            previous = list(self.route)
            self.route = candidate_route
            self._current_eval = result
            self._log_action(
                "three_opt",
                None,
                previous,
                candidate_route,
                "3-opt improvement",
                total_energy=result.total_energy,
                flight_energy=result.flight_energy,
                charging_energy=result.charging_energy,
            )
            return True
        self._log_action(
            "three_opt",
            None,
            self.route,
            self.route,
            "3-opt (no improvement)",
            total_energy=self._current_eval.total_energy,
            flight_energy=self._current_eval.flight_energy,
            charging_energy=self._current_eval.charging_energy,
        )
        return False

    #======================================================================================
    # Alternate relay insertion, node insertion, and 3-opt improvement until stable.

    def _iterative_expand(self, remaining_pool: List[MCUNode]) -> None:
        while True:
            added_relay = self._insert_relays()
            added_node = self._use_remaining_budget(remaining_pool)
            if added_relay or added_node:
                continue
            improved = self._improve_with_three_opt()
            if not improved:
                break

    #======================================================================================
    # Remove route nodes until the route fits within the UAV energy budget.

    def _prune_for_budget(self) -> None:
        budget = config.UAV_DEFAULTS.initial_energy
        self._ensure_eval()
        while (not self._current_eval.feasible or self._current_eval.total_energy > budget) and len(self.route) > 2:
            best: PruneCandidate | None = None
            original_charges = set(self.charge_nodes)
            for idx, node in enumerate(self.route[1:-1], start=1):
                charge_nodes = set(original_charges)
                charge_nodes.discard(node)
                candidate_route = self.route[:idx] + self.route[idx + 1 :]
                saved = self.charge_nodes
                self.charge_nodes = charge_nodes
                sim_ignore = self._evaluate(candidate_route, ignore_budget=True)
                self.charge_nodes = saved
                energy_score = sim_ignore.total_energy
                if best is None or energy_score + 1e-6 < best.energy:
                    best = PruneCandidate(
                        route=candidate_route,
                        node=node,
                        energy=energy_score,
                    )
            if not best:
                break
            previous = list(self.route)
            removed = best.node
            self.route = best.route
            self.charge_nodes.discard(removed)
            self._current_eval = self._evaluate(self.route)
            self._log_action(
                "prune",
                removed,
                previous,
                self.route,
                "drop node to fit energy budget",
                total_energy=self._current_eval.total_energy,
                flight_energy=self._current_eval.flight_energy,
                charging_energy=self._current_eval.charging_energy,
            )

    #======================================================================================
    # Try all insertion positions for one node and keep the cheapest feasible result.

    def _try_best_insertion(self, node_name: str, needs_charge: bool, phase: str) -> bool:
        if node_name in self.route:
            return False
        base_energy = self._current_eval.total_energy
        best_route: List[str] | None = None
        best_eval: SimulationResult | None = None
        best_delta = float("inf")
        charge_bonus = {node_name} if needs_charge else None
        for idx in range(1, len(self.route)):
            tentative = self.route[:idx] + [node_name] + self.route[idx:]
            result = self._evaluate(tentative, extra_charge=charge_bonus)
            if not result.feasible:
                continue
            delta = result.total_energy - base_energy
            if delta < best_delta - 1e-6:
                best_delta = delta
                best_route = tentative
                best_eval = result
        if best_route and best_eval:
            previous = list(self.route)
            self.route = best_route
            self._current_eval = best_eval
            if needs_charge:
                self.charge_nodes.add(node_name)
            self._log_action(
                phase,
                node_name,
                previous,
                best_route,
                "best insertion",
                total_energy=best_eval.total_energy,
                flight_energy=best_eval.flight_energy,
                charging_energy=best_eval.charging_energy,
            )
            return True
        return False

    #======================================================================================
    # Find the closest MCU name to one origin point.

    def _closest(self, origin: str, nodes: Iterable[MCUNode]) -> str:
        best_name = None
        best_dist = float("inf")
        origin_coords = self._coords(origin)
        for node in nodes:
            dist = euclidean(origin_coords, node.coords)
            if dist < best_dist:
                best_dist = dist
                best_name = node.name
        if best_name is None:
            raise RuntimeError("No reachable nodes found")
        return best_name

    #======================================================================================
    # Ensure the cached route evaluation exists.

    def _ensure_eval(self) -> None:
        if self._current_eval is None:
            self._current_eval = self._evaluate(self.route)

    #======================================================================================
    # Evaluate a route with optional extra charging nodes and optional budget relaxation.

    def _evaluate(
        self,
        route: List[str],
        extra_charge: Iterable[str] | None = None,
        ignore_budget: bool = False,
    ) -> SimulationResult:
        sim_route = route[1:]
        charge_nodes = set(self.charge_nodes)
        if extra_charge:
            charge_nodes.update(extra_charge)
        problem = self.problem
        if ignore_budget:
            problem = self.problem.clone()
            problem.uav.remaining_energy = config.UAV_DEFAULTS.initial_energy * 10.0
        result = simulate_route(
            problem,
            sim_route,
            charge_nodes,
            charge_target=self._charge_target,
        )
        if result.feasible:
            spent = result.flight_energy + result.charging_energy
            result.total_energy = spent
            remaining = config.UAV_DEFAULTS.initial_energy - spent
            result.remaining_energy = max(0.0, remaining)
        return result

    #======================================================================================
    # Evaluate only the inner route used by the 3-opt heuristic.

    def _eval_inner(self, inner_route: Sequence[str]) -> float:
        candidate = [HOME] + list(inner_route) + [HOME]
        result = self._evaluate(candidate)
        if not result.feasible:
            return float("inf")
        return result.total_energy

    #======================================================================================
    # Resolve the 2D coordinates for HOME or one MCU.

    def _coords(self, name: str) -> Tuple[float, float]:
        return (
            config.UAV_DEFAULTS.home_position if name == HOME else self.problem.mcus[name].coords
        )

    #======================================================================================
    # Decide which next-charging nodes should be promoted immediately.

    def _select_next_charging(
        self, next_nodes: Sequence[MCUNode], charging_nodes: Sequence[MCUNode]
    ) -> Tuple[List[MCUNode], List[MCUNode]]:
        queue = list(next_nodes)
        if not queue:
            return [], []
        if len(queue) > len(charging_nodes) and len(queue) > self._n_safe:
            return queue, []
        return [], queue

    #======================================================================================
    # Estimate a safe number of fully charged nodes the UAV can handle.

    def _compute_n_safe(self) -> int:
        nodes = list(self.problem.mcus.values())
        if len(nodes) <= 1:
            return len(nodes)
        max_dist = 0.0
        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                dist = euclidean(nodes[i].coords, nodes[j].coords)
                if dist > max_dist:
                    max_dist = dist
        if max_dist <= 0:
            max_dist = 1.0
        flight_energy, _ = flight_energy_between(max_dist, True, True)
        charge_energy = energy_for_charging(100.0)
        per_node = flight_energy + charge_energy
        if per_node <= 0:
            return len(nodes)
        budget = config.UAV_DEFAULTS.initial_energy
        capacity = int(max(0.0, budget - flight_energy) // per_node)
        capacity = max(1, capacity)
        return min(len(nodes), capacity)

    #======================================================================================
    # Compute the hop energy between two route points using current charging states.

    def _edge_energy(self, start: str, end: str) -> float:
        if start == end:
            return 0.0
        start_coords = self._coords(start)
        end_coords = self._coords(end)
        distance = euclidean(start_coords, end_coords)
        start_is_charging = start == HOME or (start != HOME and start in self.charge_nodes)
        end_is_charging = end == HOME or (end != HOME and end in self.charge_nodes)
        energy, _ = flight_energy_between(distance, start_is_charging, end_is_charging)
        return energy

    #======================================================================================
    # Lower the charge target stepwise until the route fits the energy budget if needed.

    def _adjust_charge_target_if_needed(self) -> None:
        budget = config.UAV_DEFAULTS.initial_energy
        self._ensure_eval()
        if self._current_eval.feasible and self._current_eval.total_energy <= budget:
            return
        for level in (90.0, 80.0, 70.0, 60.0, 50.0):
            if self._charge_target <= level:
                continue
            self._charge_target = level
            self._current_eval = self._evaluate(self.route)
            self._log_action(
                "target_adjust",
                None,
                self.route,
                self.route,
                f"charging target -> {level:.0f}%",
                total_energy=self._current_eval.total_energy,
                flight_energy=self._current_eval.flight_energy,
                charging_energy=self._current_eval.charging_energy,
            )
            if self._current_eval.feasible and self._current_eval.total_energy <= budget:
                break

    #======================================================================================
    # Estimate the maximum number of minimally recharged nodes the UAV can support.

    def _compute_n_max(self) -> int:
        nodes = list(self.problem.mcus.values())
        if len(nodes) <= 1:
            return len(nodes)
        min_dist = float("inf")
        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                dist = euclidean(nodes[i].coords, nodes[j].coords)
                if dist < min_dist:
                    min_dist = dist
        if min_dist <= 0:
            min_dist = 1.0
        flight_energy, _ = flight_energy_between(min_dist, True, True)
        recharge_energy = energy_for_charging(50.0)
        per_node = flight_energy + recharge_energy
        if per_node <= 0:
            return len(nodes)
        budget = config.UAV_DEFAULTS.initial_energy
        capacity = int(max(0.0, budget - flight_energy) // per_node)
        capacity = max(1, capacity)
        return min(len(nodes), capacity)

    #======================================================================================
    # Estimate the worst-case service time for n_max nodes under minimal spacing.

    def _compute_t_max(self) -> float:

        nodes = list(self.problem.mcus.values())
        if len(nodes) <= 1 or self._n_max <= 0:
            return 0.0
        min_dist = float("inf")
        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                dist = euclidean(nodes[i].coords, nodes[j].coords)
                if dist < min_dist:
                    min_dist = dist
        if min_dist <= 0:
            min_dist = 1.0
        _, flight_time = flight_energy_between(min_dist, True, True)
        charge_time = (50.0 / 100.0) * config.ENERGY.charging_full_time
        per_node_time = flight_time + charge_time
        return flight_time + per_node_time * self._n_max

    #======================================================================================
    # Precompute promising relay candidates for each directed edge in the route graph.

    def _build_relay_catalog(self) -> None:
        nodes = list(self.problem.mcus.keys())
        all_points = [HOME] + nodes
        catalog: Dict[Tuple[str, str], List[Dict[str, float]]] = {}
        for a in all_points:
            for b in all_points:
                if a == b:
                    continue
                direct = self._edge_energy(a, b)
                if direct <= 0:
                    continue
                bucket: List[Dict[str, float]] = []
                for relay in nodes:
                    if relay in (a, b):
                        continue
                    total = self._edge_energy(a, relay) + self._edge_energy(relay, b)
                    if total < 1.5 * direct - 1e-6:
                        bucket.append({"relay": relay, "delta": total - direct, "total": total})
                if bucket:
                    bucket.sort(key=lambda item: item["delta"])
                    catalog[(a, b)] = bucket
        self._relay_catalog = catalog

    #======================================================================================
    # Convert the relay catalog into a serializable structure for reporting.

    def _serialize_relay_catalog(self) -> List[Dict[str, object]]:
        order = [HOME] + sorted(self.problem.mcus.keys())
        entries: List[Dict[str, object]] = []
        for i, start in enumerate(order):
            for j in range(i + 1, len(order)):
                end = order[j]
                relays = [
                    {
                        "relay": item["relay"],
                        "delta": item["delta"],
                        "total": item["total"],
                    }
                    for item in self._relay_catalog.get((start, end), [])
                ]
                entries.append({"start": start, "end": end, "relays": relays})
        return entries

    #======================================================================================
    # Strip HOME endpoints from a route for log output.

    def _route_view(self, route: Sequence[str]) -> List[str]:
        if len(route) <= 2:
            return []
        return list(route[1:-1])

    #======================================================================================
    # Append one action record to the planner construction log.

    def _log_action(
        self,
        phase: str,
        node: str | None,
        route_before: Sequence[str],
        route_after: Sequence[str],
        note: str,
        details: Dict[str, object] | None = None,
        total_energy: float | None = None,
        flight_energy: float | None = None,
        charging_energy: float | None = None,
    ) -> None:
        self._action_log.append(
            {
                "phase": phase,
                "node": node,
                "route_before": self._route_view(route_before),
                "route_after": self._route_view(route_after),
                "note": note,
                "details": details or {},
                "total_energy": total_energy,
                "flight_energy": flight_energy,
                "charging_energy": charging_energy,
            }
        )


__all__ = ["OurMethodPlanner"]
