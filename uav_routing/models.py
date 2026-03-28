# This file defines the shared data models used by routing and simulation code.
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, MutableMapping, Tuple

from . import config
from .energy import optimal_speed

Point = config.Point


#==========================================================================================
# Compute Euclidean distance between two 2D points.

def euclidean(a: Point, b: Point) -> float:
    ax, ay = a
    bx, by = b
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5


@dataclass
class MCUNode:
    name: str
    coords: Point
    battery_capacity: float
    consumption_rate: float
    last_update_time: float = 0.0

    #======================================================================================
    # Update MCU battery state to reflect elapsed time.

    def consume(self, current_time: float) -> None:

        if current_time <= self.last_update_time:
            return
        delta = current_time - self.last_update_time
        self.battery_capacity = max(0.0, self.battery_capacity - delta * self.consumption_rate * 100.0)
        self.last_update_time = current_time

    #======================================================================================
    # Check whether an MCU battery is below a threshold percentage.

    def needs_charging(self, threshold: float) -> bool:
        return self.battery_capacity < threshold * 100.0

    #======================================================================================
    # Copy the MCU node state.

    def clone(self) -> "MCUNode":
        return MCUNode(
            name=self.name,
            coords=self.coords,
            battery_capacity=self.battery_capacity,
            consumption_rate=self.consumption_rate,
            last_update_time=self.last_update_time,
        )


@dataclass
class UAVState:
    pos: Point
    remaining_energy: float
    time: float = 0.0
    path: List[str] = field(default_factory=list)

    #======================================================================================
    # Spend UAV energy and reject invalid negative credits.

    def expend(self, amount: float) -> None:
        if amount < 0:
            raise ValueError("Cannot credit energy")
        self.remaining_energy -= amount
        if self.remaining_energy < 0:
            raise RuntimeError("UAV depleted its energy budget")

    #======================================================================================
    # Move the UAV to a new position and advance time.

    def move_to(self, coords: Point, time_spent: float) -> None:
        self.pos = coords
        self.time += time_spent

    #======================================================================================
    # Record a visited node in the UAV path history.

    def add_visit(self, node_name: str) -> None:
        self.path.append(node_name)


@dataclass
class ProblemInstance:
    mcus: Dict[str, MCUNode]
    uav: UAVState
    cruise_speed: float

    #======================================================================================
    # Build a problem instance from config-level MCU definitions.

    @classmethod
    def from_config(
        cls,
        mcu_def: MutableMapping[str, MutableMapping[str, float | Point]] | None = None,
    ) -> "ProblemInstance":
        mcu_map: Dict[str, MCUNode] = {}
        for name, info in (mcu_def or config.DEFAULT_MCUS).items():
            mcu_map[name] = MCUNode(
                name=name,
                coords=info["coords"],
                battery_capacity=float(info["battery_capacity"]),
                consumption_rate=float(info["consumption_rate"]),
            )
        cruise_speed = config.UAV_DEFAULTS.cruise_speed or optimal_speed()
        uav = UAVState(
            pos=config.UAV_DEFAULTS.home_position,
            remaining_energy=config.UAV_DEFAULTS.initial_energy,
        )
        return cls(mcus=mcu_map, uav=uav, cruise_speed=cruise_speed)

    #======================================================================================
    # Deep-copy the full problem state for planning or simulation.

    def clone(self) -> "ProblemInstance":
        return ProblemInstance(
            mcus={name: node.clone() for name, node in self.mcus.items()},
            uav=UAVState(
                pos=self.uav.pos,
                remaining_energy=self.uav.remaining_energy,
                time=self.uav.time,
                path=list(self.uav.path),
            ),
            cruise_speed=self.cruise_speed,
        )

    #======================================================================================
    # Return MCU nodes that are not yet marked as visited.

    def unvisited(self, visited: Iterable[str]) -> List[MCUNode]:
        return [node for name, node in self.mcus.items() if name not in visited]


__all__ = ["MCUNode", "UAVState", "ProblemInstance", "Point", "euclidean"]
