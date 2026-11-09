"""Temporary example: keep the initial velocity and heading."""
from __future__ import annotations

import torch


def compute_action(obs: torch.Tensor, env) -> torch.Tensor:
    """Return zero acceleration and curvature, normalized as (N, 2).

    The simulator has no drag, so these inputs preserve the initial speed and
    heading. Replace this function when implementing the actual controller.
    """
    return env.v.new_zeros((env.num_envs, 2))
