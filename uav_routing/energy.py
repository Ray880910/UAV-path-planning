# This file provides the UAV power model and reusable flight energy helpers.
from __future__ import annotations

from functools import lru_cache
from typing import Iterable, Optional, Tuple

from .config import ENERGY


#==========================================================================================
# Compute propulsion power at a given forward speed.

def power(speed: float) -> float:

    if speed <= 0:
        raise ValueError("Speed must be positive to evaluate the power model")
    p0 = ENERGY.p0 * (1.0 + 3.0 * (speed ** 2 / ENERGY.u_tip**2))
    pi = ENERGY.pi * ((
        (1.0 + (speed**4) / (4.0 * ENERGY.v0**4)) ** 0.5
        - (speed**2) / (2.0 * ENERGY.v0**2)) ** 0.5
    )
    pd = 0.5 * ENERGY.d0 * ENERGY.air_density * ENERGY.rotor_solidity
    pd *= ENERGY.disk_area * speed**3
    return p0 + pi + pd


#==========================================================================================
# Convert travel distance and speed into flight time.

def flight_time(distance: float, speed: float) -> float:

    if speed <= 0:
        raise ValueError("Speed must be positive")
    return distance / speed


@lru_cache(maxsize=1)
#==========================================================================================
# Find the cruise speed that minimizes energy consumed per meter.

def optimal_speed() -> float:

    lo = ENERGY.min_speed
    hi = ENERGY.max_speed
    tolerance = getattr(ENERGY, "optimal_speed_tolerance", 1e-3)

    #======================================================================================
    # Evaluate the energy-per-meter ratio for one candidate speed.

    def ratio(v: float) -> float:
        return power(v) / v

    while hi - lo > tolerance:
        m1 = lo + (hi - lo) / 3.0
        m2 = hi - (hi - lo) / 3.0
        if ratio(m1) < ratio(m2):
            hi = m2
        else:
            lo = m1
    return (lo + hi) / 2.0


#==========================================================================================
# Compute flight energy for a straight segment.

def energy_for_flight(distance: float, speed: Optional[float] = None) -> float:

    if distance <= 0:
        return 0.0
    v = speed or optimal_speed()
    return power(v) * flight_time(distance, v)


#==========================================================================================
# Sum flight energy across multiple straight segments.

def batch_energy_for_flights(distances: Iterable[float], speed: Optional[float] = None) -> float:

    return sum(energy_for_flight(d, speed) for d in distances)


#==========================================================================================
# Return the discrete energy cost for takeoff.

def takeoff_energy() -> float:
    return ENERGY.takeoff_energy


#==========================================================================================
# Return the discrete energy cost for landing.

def landing_energy() -> float:
    return ENERGY.landing_energy


#==========================================================================================
# Compute charging energy from a requested MCU battery increase.

def energy_for_charging(delta_percent: float) -> float:

    if delta_percent <= 0:
        return 0.0
    return delta_percent * ENERGY.charging_energy_per_percent


#==========================================================================================
# Approximate energy, time, and distance during a linear acceleration profile.

def acceleration_profile_energy(
    start_speed: float,
    end_speed: float,
    acceleration: float,
    steps: int = 40,
) -> Tuple[float, float, float]:
    if acceleration <= 0:
        raise ValueError("Acceleration must be positive")
    delta_v = end_speed - start_speed
    if abs(delta_v) < 1e-9:
        return 0.0, 0.0, 0.0
    duration = abs(delta_v) / acceleration
    dt = duration / steps
    energy = 0.0
    distance = 0.0
    for step in range(steps):
        frac = (step + 0.5) / steps
        speed = start_speed + frac * delta_v
        abs_speed = abs(speed)
        energy += power(max(abs_speed, 1e-6)) * dt
        distance += abs_speed * dt
    return energy, duration, distance


#==========================================================================================
# Model the sensing pass flown near an MCU.

def _collect_segment(duration: float) -> Tuple[float, float, float]:
    if duration <= 0:
        return 0.0, 0.0, 0.0
    distance = ENERGY.collect_speed * duration
    energy = energy_for_flight(distance, ENERGY.collect_speed)
    return energy, duration, distance


#==========================================================================================
# Model the pure cruise portion of a hop.

def _cruise_segment(distance: float, speed: float) -> Tuple[float, float, float]:
    if distance <= 0 or speed <= 0:
        return 0.0, 0.0, 0.0
    return energy_for_flight(distance, speed), distance / speed, distance


#==========================================================================================
# Combine collection, acceleration, cruise, and discrete phases into one hop cost.

def _profile_energy(
    distance: float,
    start_collect: float,
    accel: Tuple[float, float] | None,
    decel: Tuple[float, float] | None,
    end_collect: float,
    include_takeoff: bool,
    include_landing: bool,
) -> Tuple[float, float]:
    cruise_speed = optimal_speed()
    energy = 0.0
    time = 0.0
    contributions = 0.0
    segments: dict[str, Tuple[float, float, float]] = {}
    if start_collect > 0:
        seg = _collect_segment(start_collect)
        segments["start_collect"] = seg
        contributions += seg[2]
    if accel:
        seg = acceleration_profile_energy(accel[0], accel[1], ENERGY.acceleration)
        segments["accel"] = seg
        contributions += seg[2]
    if decel:
        seg = acceleration_profile_energy(decel[0], decel[1], ENERGY.acceleration)
        segments["decel"] = seg
        contributions += seg[2]
    if end_collect > 0:
        seg = _collect_segment(end_collect)
        segments["end_collect"] = seg
        contributions += seg[2]
    cruise_distance = max(0.0, distance - contributions)
    cruise_seg = _cruise_segment(cruise_distance, cruise_speed)
    if include_takeoff:
        energy += takeoff_energy()
    if "start_collect" in segments:
        e, t, _ = segments["start_collect"]
        energy += e
        time += t
    if "accel" in segments:
        e, t, _ = segments["accel"]
        energy += e
        time += t
    e, t, _ = cruise_seg
    energy += e
    time += t
    if "decel" in segments:
        e, t, _ = segments["decel"]
        energy += e
        time += t
    if "end_collect" in segments:
        e, t, _ = segments["end_collect"]
        energy += e
        time += t
    if include_landing:
        energy += landing_energy()
    return energy, time


#==========================================================================================
# Compute hop energy and time from distance and endpoint charging states.

def flight_energy_between(
    distance: float,
    start_is_charging: bool,
    end_is_charging: bool,
) -> Tuple[float, float]:

    if distance <= 0:
        return 0.0, 0.0
    v_collect = ENERGY.collect_speed
    v_opt = optimal_speed()
    if not start_is_charging and not end_is_charging:
        return _profile_energy(
            distance,
            start_collect=ENERGY.collect_duration / 2.0,
            accel=(v_collect, v_opt),
            decel=(v_opt, v_collect),
            end_collect=ENERGY.collect_duration / 2.0,
            include_takeoff=False,
            include_landing=False,
        )
    if not start_is_charging and end_is_charging:
        return _profile_energy(
            distance,
            start_collect=ENERGY.collect_duration / 2.0,
            accel=(v_collect, v_opt),
            decel=(v_opt, 0.0),
            end_collect=0.0,
            include_takeoff=False,
            include_landing=True,
        )
    if start_is_charging and not end_is_charging:
        return _profile_energy(
            distance,
            start_collect=0.0,
            accel=(0.0, v_opt),
            decel=(v_opt, v_collect),
            end_collect=ENERGY.collect_duration / 2.0,
            include_takeoff=True,
            include_landing=False,
        )
    return _profile_energy(
        distance,
        start_collect=0.0,
        accel=(0.0, v_opt),
        decel=(v_opt, 0.0),
        end_collect=0.0,
        include_takeoff=True,
        include_landing=True,
    )


__all__ = [
    "power",
    "flight_time",
    "optimal_speed",
    "energy_for_flight",
    "batch_energy_for_flights",
    "takeoff_energy",
    "landing_energy",
    "energy_for_charging",
    "acceleration_profile_energy",
    "flight_energy_between",
]
