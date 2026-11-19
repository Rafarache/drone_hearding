"""Deterministic local interactions; see ../README.md for evidence and limits."""
from dataclasses import dataclass, fields
import math
import xml.etree.ElementTree as ET

from .fence import MODEL_RADIUS_M
from .motion import normalize_angle


@dataclass(frozen=True)
class LocalConfig:
    drone_radius: float = 6.0
    drone_inner: float = 2.0
    drone_force: float = 3.6
    attraction_start: float = 4.0
    attraction_peak: float = 8.0
    attraction_cutoff: float = 18.5
    attraction_force: float = .25
    following_radius: float = 6.0
    following_gain: float = .3
    social_cap: float = .3
    body_length: float = 2.0
    body_width: float = .8
    clearance: float = .15
    hard_clearance: float = .03
    separation_force: float = .6
    acceleration: float = .5
    braking: float = .5
    steering_force: float = .1


def load_local_config(path):
    root = ET.parse(path).getroot()
    if root.tag != 'local_behavior':
        raise ValueError('Expected local_behavior configuration')
    names = {f.name for f in fields(LocalConfig)}
    if set(root.attrib) - names:
        raise ValueError('Unknown local behavior setting')
    config = LocalConfig(**{k: float(v) for k, v in root.attrib.items()})
    strengths = {'drone_force', 'attraction_force', 'separation_force', 'following_gain', 'social_cap'}
    if any(not math.isfinite(v) or v < 0 or (v == 0 and name not in strengths)
           for name, v in vars(config).items()):
        raise ValueError('Local behavior settings must be finite; strengths must be nonnegative and other settings positive')
    if not (config.drone_inner < config.drone_radius and
            config.attraction_start < config.attraction_peak < config.attraction_cutoff and
            config.hard_clearance < config.clearance):
        raise ValueError('Interaction distances must be ordered')
    return config


@dataclass(frozen=True)
class CowState:
    x: float
    y: float
    yaw: float
    vx: float = 0.0
    vy: float = 0.0
    yaw_rate: float = 0.0


def smoothstep(x):
    x = max(0., min(1., x))
    return x*x*(3.-2.*x)


def capped(x, y, limit):
    length = math.hypot(x, y)
    scale = min(1., limit / length) if length else 1.
    return x*scale, y*scale


def rectangle_gap(a, b, ha, hb, config, relative_travel=(0., 0.)):
    """Largest separating-axis gap and its normal from a to b.

    Four axes exactly detect oriented-box overlap. Positive gap is a
    conservative lower bound on Euclidean clearance, not an exact distance.
    Optional relative half-travel reserves projected translation on every axis.
    """
    dx, dy = b.x-a.x, b.y-a.y
    best = (-math.inf, 1., 0.)
    for nx, ny in (ha, (-ha[1], ha[0]), hb, (-hb[1], hb[0])):
        center = dx*nx + dy*ny
        ra = config.body_length/2 * abs(nx*ha[0]+ny*ha[1]) + config.body_width/2 * abs(-nx*ha[1]+ny*ha[0])
        rb = config.body_length/2 * abs(nx*hb[0]+ny*hb[1]) + config.body_width/2 * abs(-nx*hb[1]+ny*hb[0])
        gap = abs(center)-ra-rb-abs(relative_travel[0]*nx+relative_travel[1]*ny)
        if gap > best[0]:
            sign = 1. if center >= 0 else -1.
            best = gap, sign*nx, sign*ny
    return best


def projected_state(state, command, seconds):
    """Constant-twist body pose, including backward movement."""
    linear, angular = command
    yaw = state.yaw + angular*seconds
    if abs(angular) < 1e-9:
        x = state.x + linear*seconds*math.cos(state.yaw)
        y = state.y + linear*seconds*math.sin(state.yaw)
    else:
        x = state.x + linear/angular*(math.sin(yaw)-math.sin(state.yaw))
        y = state.y - linear/angular*(math.cos(yaw)-math.cos(state.yaw))
    return CowState(x, y, yaw)


def swept_gap(a, b, command_a, command_b, dt, config):
    """Conservative body gap throughout a tick, not just at its endpoint.

    Four interval midpoints cover the curved motion. Subtract the maximum
    projected translation and corner travel from each midpoint to its interval
    ends. Tangential translation must not consume separating-axis clearance.
    """
    if command_a[1] == command_b[1] == 0:
        pa, pb = projected_state(a, command_a, dt/2), projected_state(b, command_b, dt/2)
        ha, hb = (math.cos(a.yaw), math.sin(a.yaw)), (math.cos(b.yaw), math.sin(b.yaw))
        travel = ((command_b[0]*hb[0]-command_a[0]*ha[0])*dt/2,
                  (command_b[0]*hb[1]-command_a[0]*ha[1])*dt/2)
        return rectangle_gap(pa, pb, ha, hb, config, travel)[0]
    radius = math.hypot(config.body_length, config.body_width)/2
    half_interval = dt/8
    minimum = math.inf
    for fraction in (.125, .375, .625, .875):
        pa = projected_state(a, command_a, dt*fraction)
        pb = projected_state(b, command_b, dt*fraction)
        ha, hb = (math.cos(pa.yaw), math.sin(pa.yaw)), (math.cos(pb.yaw), math.sin(pb.yaw))
        gap, nx, ny = rectangle_gap(pa, pb, ha, hb, config)
        closing_bound = abs(command_a[0]*(ha[0]*nx+ha[1]*ny)) + abs(command_b[0]*(hb[0]*nx+hb[1]*ny))
        # Heading changes can alter projected translation within this interval.
        closing_bound += (abs(command_a[0]*command_a[1])+abs(command_b[0]*command_b[1]))*half_interval
        closing_bound += radius*(abs(command_a[1])+abs(command_b[1]))
        travel = closing_bound*half_interval
        minimum = min(minimum, gap-travel)
    return minimum


def commands(states, drones, motion, config, previous, dt, diagnostics=None, fence=None):
    """One synchronous update. Forces are dimensionless; speeds use SI units."""
    if dt <= 0 or not math.isfinite(dt):
        return {name: (0., 0.) for name in states}
    dt = min(dt, motion.control_period_seconds)
    names = sorted(states)
    headings = {n: (math.cos(states[n].yaw), math.sin(states[n].yaw)) for n in names}
    attraction = {n: [0., 0., 0] for n in names}
    following = {n: [0., 0., 0] for n in names}
    separation = {n: [0., 0.] for n in names}
    nearby = {n: [] for n in names}
    body_radius = math.hypot(config.body_length, config.body_width)/2
    fence_radius = max(body_radius, MODEL_RADIUS_M)
    # Broad phase covers body extents, reaction travel and relative stopping.
    reach = 2*body_radius + config.clearance + 2*motion.linear_velocity_mps*dt + (2*motion.linear_velocity_mps)**2/(2*config.braking)
    range_sq = max(reach, config.attraction_cutoff, config.following_radius)**2
    for i, name in enumerate(names):
        a = states[name]
        for other in names[i+1:]:
            b = states[other]
            dx, dy = b.x-a.x, b.y-a.y
            d2 = dx*dx+dy*dy
            if d2 > range_sq:
                continue
            distance = math.sqrt(d2)
            if config.attraction_start < distance < config.attraction_cutoff:
                fraction = ((distance-config.attraction_start)/(config.attraction_peak-config.attraction_start)
                            if distance <= config.attraction_peak else
                            (config.attraction_cutoff-distance)/(config.attraction_cutoff-config.attraction_peak))
                force = config.attraction_force*smoothstep(fraction)/distance
                for key, sign in ((name, 1), (other, -1)):
                    attraction[key][0] += sign*force*dx
                    attraction[key][1] += sign*force*dy
                    attraction[key][2] += 1
            if distance < config.following_radius:
                for key, neighbor in ((name, b), (other, a)):
                    if neighbor.vx**2+neighbor.vy**2 > .02**2:
                        following[key][0] += neighbor.vx
                        following[key][1] += neighbor.vy
                        following[key][2] += 1
            if distance <= reach:
                gap, nx, ny = rectangle_gap(a, b, headings[name], headings[other], config)
                nearby[name].append((other, gap, nx, ny))
                nearby[other].append((name, gap, -nx, -ny))
                if gap < config.clearance:
                    force = config.separation_force*smoothstep((config.clearance-gap)/config.clearance)
                    separation[name][0] -= force*nx
                    separation[name][1] -= force*ny
                    separation[other][0] += force*nx
                    separation[other][1] += force*ny
    desired = {}
    forces = {}
    for name in names:
        cow = states[name]
        fx = fy = 0.
        for x, y in drones:
            dx, dy = cow.x-x, cow.y-y
            d2 = dx*dx+dy*dy
            if 0 < d2 < config.drone_radius**2:
                distance = math.sqrt(d2)
                force = config.drone_force*smoothstep((config.drone_radius-distance)/(config.drone_radius-config.drone_inner))/distance
                fx += force*dx
                fy += force*dy
        fx, fy = capped(fx, fy, config.drone_force)
        ax, ay, count = attraction[name]
        ax, ay = (ax/count, ay/count) if count else (0., 0.)
        vx, vy, count = following[name]
        if count:
            ax += config.following_gain*vx/(count*motion.linear_velocity_mps)
            ay += config.following_gain*vy/(count*motion.linear_velocity_mps)
        ax, ay = capped(ax, ay, config.social_cap)
        sx, sy = capped(*separation[name], config.separation_force)
        fx, fy = fx+ax+sx, fy+ay+sy
        if fence:
            fx, fy = fence.steer(name, cow.x, cow.y, fence_radius, fx, fy, 1.0,
                                 math.hypot(cow.vx, cow.vy), dt, config.braking)
        magnitude = math.hypot(fx, fy)
        forces[name] = magnitude
        linear = angular = 0.
        if magnitude > motion.force_stop_threshold:
            error = normalize_angle(math.atan2(fy, fx)-cow.yaw)
            # Full-speed force remains one, independently of the original model.
            linear = motion.linear_velocity_mps*min(magnitude, 1.)*max(0., math.cos(error))
            # A cow facing away can yield backwards while making room to turn.
            # The same body-clearance checks below constrain either direction.
            if abs(error) > math.pi/2:
                linear = min(.1, motion.linear_velocity_mps*min(magnitude, 1.))*math.cos(error)
            steering = error if abs(error) > motion.heading_tolerance_rad else 0.
            angular = min(magnitude/config.steering_force, 1.)*(motion.heading_proportional_gain*steering-motion.heading_derivative_gain*cow.yaw_rate)
            angular = max(-motion.max_angular_velocity_radps, min(motion.max_angular_velocity_radps, angular))
        old = previous.get(name, (0., 0.))[0]
        linear = max(old-config.braking*dt, min(old+config.acceleration*dt, linear))
        desired[name] = linear, angular

    # Accept each command against already accepted neighbors and stationary
    # remaining neighbors. Later cows check the same pair with both commands,
    # so two individually safe turns cannot jointly consume the same gap.
    result = {}
    for name in names:
        cow = states[name]
        linear, angular = desired[name]
        hx, hy = headings[name]
        for other, gap, nx, ny in nearby[name]:
            if gap <= 0:
                linear = angular = 0.
                break
            available = max(0., gap-config.hard_clearance)
            direction = -1. if linear < 0 else 1.
            toward = direction*(hx*nx+hy*ny)
            if toward > 1e-9:
                allowed_closing = min(available/(2*dt), math.sqrt((config.braking*dt)**2+2*config.braking*available)-config.braking*dt)
                linear = direction*min(abs(linear), allowed_closing/toward)
        chosen = (0., 0.)
        def safe(candidate):
            if fence and not fence.permits(
                cow.x, cow.y, cow.yaw, fence_radius, candidate, dt, config.braking
            ):
                return False
            return all(swept_gap(cow, states[other], candidate, result.get(other, (0., 0.)), dt, config)
                       >= min(config.hard_clearance, gap)-1e-9
                       for other, gap, _, _ in nearby[name])

        for turn_scale in (1., .5, .25, .125, 0.):
            for speed_scale in (1., .5, 0.):
                candidate = linear*speed_scale, angular*turn_scale
                if safe(candidate):
                    chosen = candidate
                    break
            else:
                continue
            break
        if nearby[name] and abs(chosen[0]) < .02 and abs(chosen[1]) < .125*abs(angular):
            other, _, nx, ny = min(nearby[name], key=lambda pair: (pair[1], pair[0]))
            neighbor = states[other]
            ahead = (neighbor.x-cow.x)*hx+(neighbor.y-cow.y)*hy
            # Side-by-side bodies may have no room to rotate. Stagger their
            # centers first; stable name order resolves exact symmetry.
            toward = hx*nx+hy*ny
            if abs(toward) > 1e-6:
                direction = -1. if toward > 0 else 1.
            else:
                direction = (-1. if name < other else 1.) if abs(ahead) < .05 else (-1. if ahead > 0 else 1.)
            old = previous.get(name, (0., 0.))[0]
            yielding = max(old-config.braking*dt, min(old+config.acceleration*dt,
                                                    direction*min(.1, motion.linear_velocity_mps)))
            for turn_scale in (1., .5, .25, .125, 0.):
                candidate = yielding, angular*turn_scale
                if safe(candidate):
                    chosen = candidate
                    break
        result[name] = chosen
        if diagnostics is not None:
            diagnostics[name] = {'force': forces[name], 'requested': desired[name], 'command': result[name],
                                 'gap': min((pair[1] for pair in nearby[name]), default=math.inf)}
    return result
