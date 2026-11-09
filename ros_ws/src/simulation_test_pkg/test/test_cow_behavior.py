"""Selectable behavior must survive scenarios, frozen inputs and historical reruns."""
import xml.etree.ElementTree as ET
import pytest
from fastapi.testclient import TestClient
from simulation_test_pkg.configuration import defaults, snapshot
from simulation_test_pkg.models import Scenario
from simulation_test_pkg.server import create_app
from simulation_test_pkg.supervisor import submit_batch
from test_configuration import sources, SOURCE


def test_defaults_and_old_scenarios_choose_distinct_models():
    current = defaults(sources())
    assert current.cow_behavior == 'local_interactions'
    old = current.model_dump()
    old.pop('cow_behavior')
    assert Scenario.model_validate(old).cow_behavior == 'original'
    with pytest.raises(ValueError):
        Scenario.model_validate(dict(old, cow_behavior='other'))


@pytest.mark.parametrize('behavior', ['original', 'local_interactions'])
def test_selected_model_is_frozen_and_rerun_preserves_inputs(tmp_path, behavior):
    app = create_app(tmp_path, manage_worker=False)
    scenario = defaults(sources()).model_copy(update={'cow_behavior': behavior})
    def freeze(directory, config):
        return snapshot(directory, config, sources(), lambda *_: SOURCE/'sjtu_drone_description/worlds/farm_no_animals.world')
    submit_batch(app.state.store, {'items': [{'scenario': scenario.model_dump()}]}, freeze)
    old = app.state.store.runs()[0]
    directory = app.state.store.run_dir(old['id'])
    assert ET.parse(directory/'config/simulation.xml').getroot().find('runtime').get('cow_behavior') == behavior
    assert (directory/'config/local_behavior.xml').exists() == (behavior == 'local_interactions')
    if behavior == 'original':
        legacy = dict(old['scenario'])
        legacy.pop('cow_behavior')
        app.state.store.update(old['id'], {'scenario': legacy})
    frozen = {p.name: p.read_bytes() for p in (directory/'config').iterdir()}
    if behavior == 'local_interactions':
        local = directory/'config/local_behavior.xml'
        root = ET.parse(local)
        root.getroot().set('drone_force', '1.1')
        root.write(local)
        frozen[local.name] = local.read_bytes()
    with TestClient(app) as client:
        response = client.post('/api/runs/'+old['id']+'/rerun')
        assert response.status_code == 202, response.text
    new = next(r for r in app.state.store.runs() if r['id'] != old['id'])
    assert new['scenario']['cow_behavior'] == behavior
    new_dir = app.state.store.run_dir(new['id'])
    if behavior == 'local_interactions':
        assert ET.parse(new_dir/'config/local_behavior.xml').getroot().get('drone_force') == '1.1'
    assert {p.name: p.read_bytes() for p in (directory/'config').iterdir()} == frozen
