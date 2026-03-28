# This file stores shared configuration values and default MCU map definitions.
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, Tuple

Point = Tuple[float, float]
MCUProfile = Tuple[str, float, float]


@dataclass(frozen=True)
class EnergyModel:
    p0: float = 88.63
    pi: float = 108.0
    u_tip: float = 120.0
    v0: float = 4.03
    d0: float = 0.6
    air_density: float = 1.225
    rotor_solidity: float = 0.05
    disk_area: float = 0.503
    min_speed: float = 1.0
    max_speed: float = 25.0
    optimal_speed_step: float = 0.01
    optimal_speed_tolerance: float = 1e-4
    takeoff_energy: float = 5493.0
    landing_energy: float = 2950.0
    charging_energy_per_percent: float = 313.0
    charge_target: float = 100.0
    charging_full_time: float = 52 * 60.0
    acceleration: float = 2.0
    collect_speed: float = 7.5
    collect_duration: float = 4.0
    flight_altitude: float = 50.0
    vertical_acceleration: float = 2.0
    takeoff_time: float = 25.0
    landing_time: float = 25.0
    min_recharge_percent: float = 50.0


@dataclass(frozen=True)
class PlannerThresholds:
    charging_threshold: float = 0.2
    next_charging_threshold: float = 0.4
    relay_distance_threshold: float = 1200.0


@dataclass(frozen=True)
class UAVConfig:
    initial_energy: float = 250000.0
    cruise_speed: float | None = None
    home_position: Point = (0.0, 0.0)


ENERGY = EnergyModel()
THRESHOLDS = PlannerThresholds()
UAV_DEFAULTS = UAVConfig()

MCU_PROFILES: Tuple[MCUProfile, ...] = (
    ("A", 35.0, 4.4e-06),
    ("B", 62.0, 4.9e-06),
    ("C", 41.0, 4.3e-06),
    ("D", 18.0, 4.8e-06),
    ("E", 29.0, 4.6e-06),
    ("F", 55.0, 5.0e-06),
    ("G", 24.0, 4.7e-06),
    ("H", 67.0, 4.2e-06),
    ("I", 21.0, 5.1e-06),
    ("J", 47.0, 4.5e-06),
    ("K", 39.0, 5.2e-06),
    ("L", 76.0, 4.3e-06),
    ("M", 58.0, 4.85e-06),
    ("N", 32.0, 5.0e-06),
    ("O", 44.0, 4.95e-06),
    ("P", 23.0, 5.3e-06),
    ("Q", 51.0, 4.6e-06),
    ("R", 27.0, 4.4e-06),
    ("S", 65.0, 5.4e-06),
    ("T", 37.0, 4.7e-06),
)

MAP1_COORDS: Tuple[Tuple[str, Point], ...] = (
    ("A", (150.0, 250.0)),
    ("B", (450.0, 200.0)),
    ("C", (700.0, 150.0)),
    ("D", (900.0, 450.0)),
    ("E", (400.0, 600.0)),
    ("F", (200.0, 720.0)),
    ("G", (50.0, 950.0)),
    ("H", (500.0, 850.0)),
    ("I", (850.0, 720.0)),
    ("J", (780.0, 580.0)),
    ("K", (975.0, 250.0)),
    ("L", (200.0, 400.0)),
    ("M", (650.0, 350.0)),
    ("N", (900.0, 80.0)),
    ("O", (1000.0, 600.0)),
    ("P", (950.0, 900.0)),
    ("Q", (750.0, 950.0)),
    ("R", (300.0, 900.0)),
    ("S", (100.0, 600.0)),
    ("T", (600.0, 650.0)),
)

MAP2_COORDS: Tuple[Tuple[str, Point], ...] = (
    ("A", (639.4, 25.0)),
    ("B", (275.0, 223.2)),
    ("C", (736.5, 676.7)),
    ("D", (892.2, 86.9)),
    ("E", (421.9, 29.8)),
    ("F", (218.6, 505.4)),
    ("G", (26.5, 198.8)),
    ("H", (649.9, 544.9)),
    ("I", (220.4, 589.3)),
    ("J", (809.4, 6.5)),
    ("K", (805.8, 698.1)),
    ("L", (340.3, 155.5)),
    ("M", (957.2, 336.6)),
    ("N", (92.7, 96.7)),
    ("O", (847.5, 603.7)),
    ("P", (807.1, 729.7)),
    ("Q", (536.2, 973.1)),
    ("R", (378.5, 552.0)),
    ("S", (829.4, 618.5)),
    ("T", (861.7, 577.4)),
)

MAP3_COORDS: Tuple[Tuple[str, Point], ...] = (
    ("A", (404.0, 200.1)),
    ("B", (178.8, 248.4)),
    ("C", (759.9, 251.2)),
    ("D", (383.1, 684.3)),
    ("E", (538.6, 938.4)),
    ("F", (489.3, 421.6)),
    ("G", (613.2, 216.7)),
    ("H", (902.0, 374.0)),
    ("I", (388.1, 682.4)),
    ("J", (152.3, 660.6)),
    ("K", (850.0, 338.8)),
    ("L", (946.9, 528.7)),
    ("M", (774.5, 469.0)),
    ("N", (402.6, 269.4)),
    ("O", (7.6, 203.8)),
    ("P", (989.6, 534.3)),
    ("Q", (462.1, 900.2)),
    ("R", (605.5, 976.7)),
    ("S", (357.5, 215.8)),
    ("T", (920.8, 160.8)),
)


#==========================================================================================
# Build a full MCU definition table by combining shared battery profiles with map coords.

def _build_mcus(coords: Iterable[Tuple[str, Point]]) -> Dict[str, Dict[str, float | Point]]:
    coord_map = dict(coords)
    return {
        name: {
            "coords": coord_map[name],
            "battery_capacity": battery_capacity,
            "consumption_rate": consumption_rate,
        }
        for name, battery_capacity, consumption_rate in MCU_PROFILES
    }


DEFAULT_MCUS = _build_mcus(MAP1_COORDS)
DEFAULT_MCUS_2 = _build_mcus(MAP2_COORDS)
DEFAULT_MCUS_3 = _build_mcus(MAP3_COORDS)

__all__ = [
    "Point",
    "EnergyModel",
    "PlannerThresholds",
    "UAVConfig",
    "ENERGY",
    "THRESHOLDS",
    "UAV_DEFAULTS",
    "DEFAULT_MCUS",
    "DEFAULT_MCUS_2",
    "DEFAULT_MCUS_3",
]
