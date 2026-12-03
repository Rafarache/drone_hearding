import pytest
from fastapi.testclient import TestClient

from simulation_test_pkg.server import create_app
from simulation_test_pkg.statistics import archived_build
from simulation_test_pkg.storage import TrajectoryWriter, atomic_json
from simulation_test_pkg.supervisor import submit_batch


def test_builds_distinguish_dirty_runs_with_the_same_revision(tmp_path):
    revision = 'a' * 40
    result = []
    for i, content in enumerate(['asset-a', 'asset-a', 'asset-b', None]):
        path = tmp_path / str(i)
        hashes = {'asset': content} if content else {}
        atomic_json(path, {'checkout': {'revision': revision, 'dirty': True,
                                        'working_tree_patch': 'same patch',
                                        'untracked_files': ['asset'],
                                        'untracked_sha256': hashes}})
        result.append(archived_build(path, str(i)))
    assert result[0]['id'] == result[1]['id']
    assert result[0]['id'] != result[2]['id']
    assert not result[3]['identified']
    assert result[3]['id'] == '3'


def test_statistics_api_uses_full_trajectory_and_marks_gaps(tmp_path, scenario, manifest):
    app = create_app(tmp_path, manage_worker=False)
    store = app.state.store
    scenario.map.width_m = 20
    scenario.map.height_m = 12
    scenario.goal.x = scenario.goal.y = 0

    def snapshot(directory, frozen):
        directory.mkdir(parents=True)
        result = dict(manifest, scenario=frozen.model_dump(), git_revision='a' * 40, git_dirty=False)
        atomic_json(directory / 'manifest.json', result)
        return result

    submit_batch(store, {'items': [{'scenario': scenario.model_dump(), 'repeats': 2}]}, snapshot)
    run, pending = store.runs()
    store.update(run['id'], {'status': 'timed_out', 'simulation_duration_s': 3.0})
    writer = TrajectoryWriter(store.run_dir(run['id']) / 'trajectory.sqlite3')

    def sample(t, cow_x, drone_x):
        writer.frame(t, [
            {'name': 'cow0', 'kind': 'cow', 'pose': [cow_x, 0, 0, 0, 0, 0, 1],
             'velocity': [0.5, 0, 0]},
            {'name': '/fixture_drone0', 'kind': 'drone', 'pose': [drone_x, 0, 3, 0, 0, 0, 1],
             'velocity': [1, 0, 0]},
        ])

    sample(0, 8, 9)
    sample(1, 4, 11)
    sample(3, 2, 13)
    writer.close()
    with TestClient(app) as client:
        builds = client.get('/api/statistics/builds').json()
        assert list(builds) == [run['id']]
        assert builds[run['id']]['identified']
        assert client.get(f"/api/runs/{pending['id']}/statistics").status_code == 409
        response = client.get(f"/api/runs/{run['id']}/statistics")
        assert response.status_code == 200
    result = response.json()
    drone, cow = result['entities']
    assert result['elapsed_s'] == 3.0 and result['cows_at_goal'] == 1
    assert result['drone_distance_m'] == 2 and result['cow_distance_m'] == 4
    assert drone['final_goal_distance_m'] == 13
    assert drone['closest_fence_distance_m'] == 0
    assert drone['outside_time_s'] == pytest.approx(0.5)
    assert drone['series'][-1] == [3, 2, 1, 13, -3, True]
    assert cow['first_goal_arrival_s'] == 1
    assert cow['final_goal_distance_m'] == 2
    assert cow['incomplete']
