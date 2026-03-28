# This file defines the shared planner result container used across routing modules.
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List


@dataclass
class PlannerResult:
    route: List[str]
    total_energy: float
    total_time: float
    visited: List[str]
    metadata: Dict[str, float] = field(default_factory=dict)


__all__ = ["PlannerResult"]
