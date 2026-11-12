"""Behavioral checks for the optional local controller, independent of ROS."""
from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace
import pytest

from cow_pkg.local_behavior import CowState, LocalConfig, commands, load_local_config, rectangle_gap


MOTION = SimpleNamespace(linear_velocity_mps=.5, max_angular_velocity_radps=1.,
                         control_period_seconds=.2, force_stop_threshold=.001,
                         heading_tolerance_rad=.05, heading_proportional_gain=1.,
                         heading_derivative_gain=.2)
CONFIG = LocalConfig()


def step(states, drones=(), previous=None):
    return commands(states, drones, MOTION, CONFIG, previous or {}, .2)


def advance(states, result):
    return {name: CowState(s.x+v*math.cos(s.yaw)*.2, s.y+v*math.sin(s.yaw)*.2,
                           s.yaw+w*.2, v*math.cos(s.yaw), v*math.sin(s.yaw), w)
            for name, s in states.items() for v, w in [result[name]]}


def test_drone_pressure_restores_walking_and_acceleration_is_bounded():
    state = {'cow': CowState(0, 0, 0)}
    previous = {}
    for _ in range(10):
        result = step(state, [(-4, 0)], previous)
        assert abs(result['cow'][0]-previous.get('cow', (0, 0))[0]) <= .10000001
        previous = result
    assert result['cow'] == pytest.approx((.5, 0))
    assert step(state, [(-6, 0)])['cow'] == (0, 0)
    assert step(state, [(-100, 0)])['cow'] == (0, 0)


def test_close_safe_cows_are_stationary_and_far_cows_regroup():
    assert step({'a': CowState(0, 0, 0), 'b': CowState(0, 1, 0)}) == {'a': (0, 0), 'b': (0, 0)}
    together = step({'a': CowState(0, 0, 0), 'b': CowState(8, 0, math.pi)})
    assert all(v > 0 for v, _ in together.values())
    assert all(v == 0 for v, _ in step({'a': CowState(0, 0, 0), 'b': CowState(20, 0, math.pi)}).values())


def test_moving_neighbor_initiates_following_and_input_order_does_not_matter():
    states = {'a': CowState(0, 0, 0), 'b': CowState(3, 0, 0, .3, 0)}
    result = step(states)
    assert result['a'][0] > 0
    assert step(dict(reversed(list(states.items())))) == result
    assert step({'a': states['a'], 'b': replace(states['b'], vx=0)})['a'][0] == 0


def test_weak_pressure_turns_promptly_without_driving_backwards():
    state = {'cow': CowState(0, 0, math.pi/2)}
    result = step(state, [(-4, 0)])['cow']
    assert result[0] < 1e-8
    assert result[1] < -.9


def test_head_on_cows_brake_without_contact_under_drone_pressure():
    states = {'a': CowState(-3, 0, 0), 'b': CowState(3, 0, math.pi)}
    previous = {}
    minimum = math.inf
    for _ in range(160):
        drones = [(states['a'].x-4, 0), (states['b'].x+4, 0)]
        previous = step(states, drones, previous)
        states = advance(states, previous)
        gap, _, _ = rectangle_gap(states['a'], states['b'], (1, 0), (-1, 0), CONFIG)
        minimum = min(minimum, gap)
    assert minimum >= CONFIG.hard_clearance-1e-6
    assert all(v < 1e-5 for v, _ in previous.values())


def test_blocked_cow_waits_and_resumes_when_blocker_moves():
    states = {'a': CowState(0, 0, 0), 'b': CowState(2.03, 0, 0)}
    blocked = step(states, [(-4, 0)])
    assert blocked['a'][0] < 1e-8
    states['b'] = CowState(10, 0, 0)
    assert step(states, [(-4, 0)], blocked)['a'][0] > 0


def test_rectangle_axes_respect_sideways_spacing_and_turn_sweep():
    a, b = CowState(0, 0, 0), CowState(0, 1, 0)
    gap, _, _ = rectangle_gap(a, b, (1, 0), (1, 0), CONFIG)
    assert gap == pytest.approx(.2)
    result = step({'a': a, 'b': b}, [(0, -4)])
    assert 0 < result['a'][1] < 1
    moved = advance({'a': a, 'b': b}, result)
    a, b = moved.values()
    assert rectangle_gap(a, b, (math.cos(a.yaw), math.sin(a.yaw)),
                         (math.cos(b.yaw), math.sin(b.yaw)), CONFIG)[0] >= CONFIG.hard_clearance


def test_overlap_holds_and_zero_time_resets_commands():
    states = {'a': CowState(0, 0, 0), 'b': CowState(0, 0, 0)}
    assert all(command == (0, 0) for command in step(states, [(-4, 0)]).values())
    assert commands(states, [], MOTION, CONFIG, {'a': (.5, 0)}, 0)['a'] == (0, 0)


def test_config_loads_production_and_rejects_unknown_or_invalid_values(tmp_path):
    path = Path(__file__).parents[1]/'config/local_behavior.xml'
    assert load_local_config(path) == CONFIG
    for attributes in ('drone_radius="nan"', 'drone_radius="1"', 'unknown="1"',
                       'hard_clearance="0.2"', 'separation_force="-0.1"'):
        target = tmp_path/'bad.xml'
        target.write_text(f'<local_behavior {attributes} />')
        with pytest.raises(ValueError):
            load_local_config(target)


@pytest.mark.parametrize('states,drones', [
    ({'a': CowState(-3, 0, 0), 'b': CowState(0, -3, math.pi/2)}, [(-5, 0), (0, -5)]),
    ({'a': CowState(-4, 0, 0), 'b': CowState(0, 0, 0)}, [(-6, 0)]),
])
def test_crossing_and_following_wait_without_body_overlap(states, drones):
    previous = {}
    for _ in range(120):
        previous = step(states, drones, previous)
        states = advance(states, previous)
        a, b = states.values()
        gap, _, _ = rectangle_gap(a, b, (math.cos(a.yaw), math.sin(a.yaw)),
                                 (math.cos(b.yaw), math.sin(b.yaw)), CONFIG)
        assert gap >= 0


def test_recorded_three_cow_stall_can_yield_without_contact():
    # Rounded from run 1490ed32 at t=715 s: the old forward-only controller
    # requested exactly zero for all three cows indefinitely at this clearance.
    states = {'cow0': CowState(5.62776, -.22539, math.radians(-19.794)),
              'cow1': CowState(5.65776, 1.00038, math.radians(-2.715)),
              'cow2': CowState(5.69563, 2.23155, math.radians(-20.210))}
    drones = [(9.26516, 4.86885), (9.64705, 3.76038)]
    initial = states.copy()
    previous = {}
    for _ in range(150):
        previous = step(states, drones, previous)
        states = advance(states, previous)
        for name, a in states.items():
            for other, b in states.items():
                if name < other:
                    gap = rectangle_gap(a, b, (math.cos(a.yaw), math.sin(a.yaw)),
                                        (math.cos(b.yaw), math.sin(b.yaw)), CONFIG)[0]
                    assert gap > 0
    # Yielding can initially move sideways; measure progress along the drone
    # pressure direction rather than requiring an arbitrary x displacement.
    drone_x = sum(x for x, _ in drones)/len(drones)
    drone_y = sum(y for _, y in drones)/len(drones)
    for name, state in states.items():
        original = initial[name]
        fx, fy = original.x-drone_x, original.y-drone_y
        progress = ((state.x-original.x)*fx+(state.y-original.y)*fy)/math.hypot(fx, fy)
        assert progress > .3


def test_backward_steps_do_not_back_into_a_cow_behind():
    states = {'a': CowState(0, 0, 0), 'b': CowState(-2.03, 0, 0)}
    result = step(states, [(4, 0)])
    assert result['a'][0] >= 0
    free = step({'a': states['a']}, [(4, 0)])
    assert -.1 <= free['a'][0] < 0


def test_cows_inside_comfort_margin_can_turn_and_separate_without_drone_pressure():
    states = {'a': CowState(0, 0, 0), 'b': CowState(0, .9, 0)}
    previous = step(states)
    assert previous['a'][1] < 0
    # A 10 cm body gap must not prohibit every turn as the old guard did.
    assert any(abs(w) > .1 for _, w in previous.values())
    for _ in range(150):
        previous = step(states, previous=previous)
        states = advance(states, previous)
        a, b = states.values()
        gap = rectangle_gap(a, b, (math.cos(a.yaw), math.sin(a.yaw)),
                            (math.cos(b.yaw), math.sin(b.yaw)), CONFIG)[0]
        assert gap > 0
    assert gap >= CONFIG.clearance-.01


def test_recorded_clearance_deadlock_makes_sustained_herd_progress():
    # Run 3766903e, t=600.007 s: the backward-yielding patch still froze cow0/1.
    states = {'cow0': CowState(5.563708, -.146239, -.399960),
              'cow1': CowState(5.339916, 1.088270, -.108423),
              'cow2': CowState(3.233987, 1.837462, .168981)}
    initial = states.copy()
    previous = {}
    halfway = None
    for tick in range(300):
        cx = sum(s.x for s in states.values())/len(states)
        cy = sum(s.y for s in states.values())/len(states)
        # Keep two drones behind the moving herd so pressure remains present.
        previous = step(states, [(cx+3.2, cy+2.4), (cx+2.4, cy+3.2)], previous)
        states = advance(states, previous)
        for name, a in states.items():
            for other, b in states.items():
                if name < other:
                    assert rectangle_gap(a, b, (math.cos(a.yaw), math.sin(a.yaw)),
                                         (math.cos(b.yaw), math.sin(b.yaw)), CONFIG)[0] > 0
        if tick == 149:
            halfway = states.copy()
    for name, state in states.items():
        assert (initial[name].x-state.x+initial[name].y-state.y)/math.sqrt(2) > 4
        assert (halfway[name].x-state.x+halfway[name].y-state.y)/math.sqrt(2) > 2


def test_joint_turns_are_safe_between_updates():
    states = {'a': CowState(0, 0, 0), 'b': CowState(0, .9, 0)}
    result = step(states, [(0, -4)])
    for _ in range(100):
        # Independently integrate the published commands at a much finer step.
        states = {name: replace(s, x=s.x+result[name][0]*math.cos(s.yaw)*.002,
                               y=s.y+result[name][0]*math.sin(s.yaw)*.002,
                               yaw=s.yaw+result[name][1]*.002)
                  for name, s in states.items()}
        a, b = states.values()
        assert rectangle_gap(a, b, (math.cos(a.yaw), math.sin(a.yaw)),
                             (math.cos(b.yaw), math.sin(b.yaw)), CONFIG)[0] >= CONFIG.hard_clearance


@pytest.mark.parametrize('states', [
    {'a': CowState(0, 0, 0), 'b': CowState(0, .805, 0)},
    # Run c751dc4a, t=100 s: Gazebo drift left a 5 mm gap. Tangential
    # yielding must remain possible even below the commanded hard clearance.
    {'cow0': CowState(7.218192, .480606, .834573),
     'cow1': CowState(6.251979, 1.494858, .501529),
     'cow2': CowState(5.993264, 2.500448, .713229)},
])
def test_near_contact_cows_can_yield_tangentially_and_regain_spacing(states):
    previous = {}
    for _ in range(200):
        previous = step(states, previous=previous)
        states = advance(states, previous)
        gaps = [rectangle_gap(a, b, (math.cos(a.yaw), math.sin(a.yaw)),
                              (math.cos(b.yaw), math.sin(b.yaw)), CONFIG)[0]
                for name, a in states.items() for other, b in states.items() if name < other]
        assert min(gaps) > 0
    assert min(gaps) >= CONFIG.clearance-.01


def test_yielding_respects_scenario_speed_cap():
    states = {'a': CowState(0, 0, 0), 'b': CowState(0, .805, 0)}
    slow = SimpleNamespace(**{**vars(MOTION), 'linear_velocity_mps': .025})
    result = commands(states, [], slow, CONFIG, {}, .2)
    assert any(abs(v) > 0 for v, _ in result.values())
    assert all(abs(v) <= slow.linear_velocity_mps for v, _ in result.values())


def test_zero_strengths_disable_interactions_without_disabling_clearance_validation(tmp_path):
    path = tmp_path / 'disabled.xml'
    path.write_text('<local_behavior drone_force="0" attraction_force="0" '
                    'separation_force="0" following_gain="0" social_cap="0" />')
    config = load_local_config(path)
    states = {'a': CowState(0, 0, 0), 'b': CowState(0, .9, 0)}
    assert commands(states, [(-3, 0)], MOTION, config, {}, .2) == {'a': (0, 0), 'b': (0, 0)}
    path.write_text('<local_behavior clearance="0" />')
    with pytest.raises(ValueError):
        load_local_config(path)
