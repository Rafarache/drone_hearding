"""Archived build labels and trajectory statistics for the comparison page."""

from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path

from .metrics import entity_metrics
from .storage import database


@lru_cache(maxsize=512)
def _read_build(path, _mtime_ns, run_id):
    try:
        manifest = json.loads(path.read_text())
    except (OSError, ValueError):
        manifest = {}
    checkout = manifest.get('checkout') or {}
    revision = checkout.get('revision') or manifest.get('git_revision')
    if revision in ('', 'unknown'):
        revision = None
    dirty = checkout.get('dirty', manifest.get('git_dirty'))
    if not isinstance(dirty, bool):
        dirty = {'true': True, 'false': False, 'clean': False, 'dirty': True}.get(
            str(dirty).lower())
    patch = checkout.get('working_tree_patch')
    untracked = checkout.get('untracked_files') or []
    hashes = checkout.get('untracked_sha256') or {}
    signature = revision if revision and dirty is False else None
    if revision and dirty and isinstance(patch, str) and all(hashes.get(p) for p in untracked):
        data = json.dumps([revision, patch, hashes], sort_keys=True)
        signature = f'{revision}:{hashlib.sha256(data.encode()).hexdigest()[:12]}'
    # Never aggregate runs whose recorded build cannot be identified reliably.
    return {'id': signature or run_id, 'revision': revision, 'dirty': dirty,
            'fingerprint': signature.split(':')[1] if signature and ':' in signature else None,
            'identified': signature is not None}


def archived_build(path, run_id):
    try:
        mtime = path.stat().st_mtime_ns
    except OSError:
        mtime = 0
    return _read_build(path, mtime, run_id)


def fence_distance(x, y, field):
    """Signed XY distance to the fence, measured from the entity's center."""
    dx = field['width_m'] / 2 - abs(x - field['center_x'])
    dy = field['height_m'] / 2 - abs(y - field['center_y'])
    if dx >= 0 and dy >= 0:
        return min(dx, dy)
    return -math.hypot(min(dx, 0), min(dy, 0))


def _entity_statistics(rows, field, goal):
    radius = goal.get('completion_radius_m', goal['radius_m'])
    result = entity_metrics(rows, (goal['x'], goal['y']), radius)
    interval = max(0.25, result['observed_duration_s'] / 239)
    series = []
    distance = outside_time = 0.0
    closest_goal = closest_fence = math.inf
    widest_excursion = 0.0
    previous = previous_point = None
    bucket = -1
    for row in rows:
        t = row['t']
        speed = math.hypot(row['vx'], row['vy'])
        to_goal = math.hypot(row['x'] - goal['x'], row['y'] - goal['y'])
        to_fence = fence_distance(row['x'], row['y'], field)
        closest_goal = min(closest_goal, to_goal)
        closest_fence = min(closest_fence, abs(to_fence))
        widest_excursion = max(widest_excursion, -to_fence)
        gap = previous is not None and t - previous['t'] > 1.000001
        if previous is not None and not gap:
            dt = t - previous['t']
            distance += math.hypot(row['x'] - previous['x'], row['y'] - previous['y'])
            old_fence = previous_point[4]
            if old_fence < 0 and to_fence < 0:
                outside_time += dt
            elif min(old_fence, to_fence) < 0:
                outside_time += dt * abs(min(old_fence, to_fence)) / abs(to_fence - old_fence)
                closest_fence = 0.0
        point = [t, distance, speed, to_goal, to_fence, gap]
        slot = int((t - result['first_sample_s']) / interval)
        if gap and series[-1] != previous_point:
            series.append(previous_point)
        if slot != bucket or gap or row is rows[-1]:
            series.append(point)
            bucket = slot
        previous, previous_point = row, point

    result.update(final_goal_distance_m=previous_point[3], closest_goal_distance_m=closest_goal,
                  closest_fence_distance_m=closest_fence, max_outside_distance_m=widest_excursion,
                  outside_time_s=outside_time if result['valid_duration_s'] else None,
                  series=series)
    return result


def run_statistics(path, run):
    """Summarize full-resolution data, returning compact series for display."""
    expected = run['entities']
    scenario = run['scenario']
    entities = []
    if Path(path).is_file():
        with database(path) as db:
            for entity in expected:
                rows = list(db.execute(
                    'SELECT * FROM positions WHERE entity=? ORDER BY t', (entity['name'],)))
                if rows:
                    stats = _entity_statistics(rows, scenario['map'], scenario['goal'])
                    stats['index'] = entity['index']
                    entities.append(stats)
    end = max((e['last_sample_s'] for e in entities), default=0)
    elapsed = run.get('simulation_duration_s')
    end = max(end, elapsed or 0)
    for entity in entities:
        entity['incomplete'] |= entity['first_sample_s'] > 0.15 or end - entity['last_sample_s'] > 0.15
    found = {entity['name'] for entity in entities}
    cows = [entity for entity in entities if entity['kind'] == 'cow']

    def total_distance(kind):
        selected = [entity for entity in entities if entity['kind'] == kind and entity['valid_duration_s']]
        return sum(entity['distance_xy_m'] for entity in selected) if selected else None

    return {'entities': entities, 'missing_entities': [e['name'] for e in expected if e['name'] not in found],
            'elapsed_s': elapsed if elapsed is not None else (end if entities else None),
            'real_duration_s': run.get('real_duration_s'),
            'cow_distance_m': total_distance('cow'), 'drone_distance_m': total_distance('drone'),
            'cows_at_goal': sum(bool(cow['final_inside_goal']) for cow in cows) if cows else None,
            'cows_expected': len(scenario['cows'])}
