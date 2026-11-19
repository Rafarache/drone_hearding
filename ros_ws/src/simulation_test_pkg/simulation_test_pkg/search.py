"""Timestamped, authoritative per-drone search memory, stored as first-seen cells."""
import json
import math
from pathlib import Path
from .storage import database


def _point(value):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError('Expected a planar point')
    result = [float(v) for v in value]
    if not all(math.isfinite(v) for v in result):
        raise ValueError('Search coordinates must be finite')
    return result


def _goal(goal):
    if goal is None:
        return None
    if len(goal['patch']) != 4:
        raise ValueError('Expected four search patch corners')
    result = {'viewpoint': _point(goal['viewpoint']), 'patch_center': _point(goal['patch_center']),
              'patch': [_point(p) for p in goal['patch']], 'strength': _score(goal['strength'])}
    if 'score' in goal:
        result['score'] = _score(goal['score'])
    return result


def _score(value):
    value = float(value)
    if not math.isfinite(value) or value < 0:
        raise ValueError('Invalid target score or strength')
    return value


def _navigation(value):
    if value is None:
        return None
    if value['active'] not in (None, 'search', 'cow'):
        raise ValueError('Invalid active navigation task')
    cow = value.get('cow')
    result = {'active': value['active'], 'search': _goal(value.get('search')),
            'cow': None if cow is None else {'position': _point(cow['position']),
                'cow': _point(cow['cow']), 'score': _score(cow['score'])}}
    camera = value.get('camera')
    if camera is not None:
        if camera['reason'] not in ('active_search', 'active_cow', 'local_cows', 'heading', 'startup_separation'):
            raise ValueError('Invalid camera focus reason')
        result['camera'] = {'position': _point(camera['position']), 'reason': camera['reason']}
    return result


def normalize_state(value):
    value = json.loads(value) if isinstance(value, str) else value
    if not isinstance(value, dict):
        raise ValueError('Expected a search-state object')
    if value.get('version') != 1 or value.get('frame_id') != 'map':
        raise ValueError('Unsupported search state version or frame')
    stamp = float(value['stamp_s'])
    grid = value['grid']
    width, height = grid['width'], grid['height']
    if type(width) is not int or type(height) is not int or not (0 < width * height <= 2000000) or min(width, height) < 1:
        raise ValueError('Invalid coverage dimensions')
    resolution = float(grid['resolution'])
    if not math.isfinite(stamp) or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Invalid search timestamp or resolution')
    cells = grid['seen_cells']
    if not isinstance(cells, list) or any(type(i) is not int or i < 0 or i >= width * height for i in cells):
        raise ValueError('Invalid searched-cell index')
    result = {'version': 1, 'frame_id': 'map', 'stamp_s': stamp,
              'grid': {'width': width, 'height': height, 'resolution': resolution,
                       'origin': _point(grid['origin']), 'seen_cells': sorted(set(cells))},
              'goal': _goal(value.get('goal'))}
    if 'navigation' in value:
        result['navigation'] = _navigation(value['navigation'])
    return result



class SearchHistory:
    def __init__(self, db):
        self.db = db
        db.executescript('''CREATE TABLE IF NOT EXISTS search_grids (
            drone TEXT PRIMARY KEY, first_t REAL, geometry TEXT);
            CREATE TABLE IF NOT EXISTS search_cells (
                drone TEXT, cell INTEGER, seen_at REAL, PRIMARY KEY(drone,cell));
            CREATE INDEX IF NOT EXISTS search_cells_time ON search_cells(drone,seen_at);
            CREATE TABLE IF NOT EXISTS search_goals (
                drone TEXT, t REAL, goal TEXT, PRIMARY KEY(drone,t));''')
        db.execute('CREATE TABLE IF NOT EXISTS navigation_states (drone TEXT, t REAL, state TEXT, PRIMARY KEY(drone,t))')
        self.previous = {}
        self.previous_navigation = {}

    def record(self, drone, t, state):
        geometry = {k: v for k, v in state['grid'].items() if k != 'seen_cells'}
        cells = set(state['grid']['seen_cells'])
        goal_json = json.dumps(state['goal'], separators=(',', ':'), allow_nan=False)
        previous = self.previous.get(drone)
        if previous:
            old_t, old_geometry, old_cells, old_goal = previous
            if t < old_t:
                return
            if geometry != old_geometry or not old_cells <= cells:
                raise ValueError('Coverage geometry changed or permanent search memory shrank')
        else:
            old_cells, old_goal = set(), ''
            self.db.execute('INSERT INTO search_grids VALUES (?,?,?)', (drone, t, json.dumps(geometry)))
        self.db.executemany('INSERT OR IGNORE INTO search_cells VALUES (?,?,?)',
                            [(drone, cell, t) for cell in sorted(cells - old_cells)])
        if goal_json != old_goal:
            self.db.execute('INSERT OR REPLACE INTO search_goals VALUES (?,?,?)', (drone, t, goal_json))
        self.previous[drone] = (t, geometry, cells, goal_json)
        if 'navigation' in state:
            navigation = json.dumps(state['navigation'], separators=(',', ':'), allow_nan=False)
            if self.previous_navigation.get(drone) != navigation:
                self.db.execute('INSERT OR REPLACE INTO navigation_states VALUES (?,?,?)', (drone, t, navigation))
                self.previous_navigation[drone] = navigation


def history(path, end=1200):
    if not Path(path).exists():
        return {'available': False, 'drones': []}
    with database(path) as db:
        tables = {r['name'] for r in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if 'search_grids' not in tables:
            return {'available': False, 'drones': []}
        drones = []
        for row in db.execute('SELECT * FROM search_grids WHERE first_t<=? ORDER BY drone', (end,)):
            drone = dict(drone=row['drone'], first_t=row['first_t'], grid=json.loads(row['geometry']))
            drone['cells'] = [[r['cell'], r['seen_at']] for r in db.execute(
                'SELECT cell,seen_at FROM search_cells WHERE drone=? AND seen_at<=? ORDER BY seen_at,cell',
                (row['drone'], end))]
            drone['goals'] = [{'t': r['t'], 'goal': json.loads(r['goal'])} for r in db.execute(
                'SELECT t,goal FROM search_goals WHERE drone=? AND t<=? ORDER BY t', (row['drone'], end))]
            if 'navigation_states' in tables:
                drone['navigation'] = [{'t': r['t'], 'state': json.loads(r['state'])} for r in db.execute(
                    'SELECT t,state FROM navigation_states WHERE drone=? AND t<=? ORDER BY t', (row['drone'], end))]
            drones.append(drone)
    return {'available': True, 'drones': drones}
