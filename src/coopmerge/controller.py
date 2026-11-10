"""Zero-input examples; replace these hooks when implementing a controller."""
from __future__ import annotations

import torch

from .v3_env import WorldState


def compute_actions(state: WorldState) -> torch.Tensor:
    """v3 hook: current state only -> (2, 2) normalized inputs, rows V1 then V2."""
    return torch.zeros((2, 2))


def compute_action(obs: torch.Tensor, env) -> torch.Tensor:
    """Kit hook: return zero acceleration and curvature, normalized as (N, 2).

    The simulator has no drag, so these inputs preserve the initial speed and
    heading. Replace this function when implementing the actual controller.
    """
    return env.v.new_zeros((env.num_envs, 2))
