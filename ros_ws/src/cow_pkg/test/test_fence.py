"""Exercise fence clearance under repeated cow motion commands."""

import math
from dataclasses import replace

import pytest

from cow_pkg.config import load_cow_config
from cow_pkg.fence import CLEARANCE_M, MODEL_RADIUS_M, Fence
from cow_pkg.local_behavior import CowState, LocalConfig, commands, projected_state
from cow_pkg.motion import force_to_velocity


@pytest.mark.parametrize('local', [False, True])
@pytest.mark.parametrize('corner', [False, True])
def test_cow_turns_away_from_fence_under_sustained_pressure(local, corner):
    motion = load_cow_config()
    dt = motion.control_period_seconds
    fence = Fence((0.0, 20.0, 0.0, 20.0), 0.12)
    state = CowState(2.8, 2.8 if corner else 10.0, -3 * math.pi / 4 if corner else math.pi)
    initial_gap = min(fence.gaps(state.x, state.y, MODEL_RADIUS_M))
    minimum_gap = initial_gap
    recovered = False
    command = (motion.linear_velocity_mps, 0.0)
    for _ in range(100):
        if local:
            push = (state.x + 1.5, state.y + (1.5 if corner else 0.0))
            command = commands({'cow': state}, [push], motion, LocalConfig(),
                               {'cow': command}, dt, fence=fence)['cow']
        else:
            fx, fy = fence.steer('cow', state.x, state.y, MODEL_RADIUS_M, -4.0,
                                 -4.0 if corner else 0.0, motion.full_speed_force,
                                 math.hypot(state.vx, state.vy), dt, 0.5)
            linear, angular = force_to_velocity(fx, fy, state.yaw, motion)
            command = next((linear * scale, angular) for scale in (1.0, 0.5, 0.0)
                           if fence.permits(state.x, state.y, state.yaw, MODEL_RADIUS_M,
                                            (linear * scale, angular), dt, 0.5))
        state = projected_state(state, command, dt)
        state = replace(state, vx=command[0] * math.cos(state.yaw),
                        vy=command[0] * math.sin(state.yaw), yaw_rate=command[1])
        gap = min(fence.gaps(state.x, state.y, MODEL_RADIUS_M))
        minimum_gap = min(minimum_gap, gap)
        recovered |= gap > minimum_gap + 0.05
    assert minimum_gap >= CLEARANCE_M
    assert recovered


def test_cow_can_move_along_fence_or_retreat_when_too_close():
    fence = Fence((0.0, 20.0, 0.0, 20.0), 0.12)
    x = 0.12 + MODEL_RADIUS_M + 0.1
    assert fence.permits(x, 10.0, math.pi / 2, MODEL_RADIUS_M, (0.25, 0.0), 0.2, 0.5)
    assert fence.permits(x, 10.0, 0.0, MODEL_RADIUS_M, (0.25, 0.0), 0.2, 0.5)
    assert not fence.permits(x, 10.0, math.pi, MODEL_RADIUS_M, (0.25, 0.0), 0.2, 0.5)
