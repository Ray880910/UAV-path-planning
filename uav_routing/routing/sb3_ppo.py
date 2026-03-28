# This file defines the placeholder PPO planner interface for future RL integration.
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from ..models import ProblemInstance
from . import PlannerResult


@dataclass
class SB3PPOPlanner:
    problem: ProblemInstance
    model_path: Optional[str] = None

    #======================================================================================
    # Return an empty placeholder plan until a trained PPO policy is provided.

    def plan(self) -> PlannerResult:
        raise NotImplementedError(
            "PPO planner is not implemented yet. Train a policy with Stable-Baselines3 "
            "and update SB3PPOPlanner.plan once available."
        )


__all__ = ["SB3PPOPlanner"]
