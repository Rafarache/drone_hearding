"""Scenario force controls must reach the controller and remain reproducible."""
import json
import shutil
import xml.etree.ElementTree as ET

import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError

from cow_pkg.local_behavior import load_local_config
from simulation_test_pkg.configuration import cow_force_defaults, defaults, snapshot
from simulation_test_pkg.models import CowForces
from simulation_test_pkg.server import create_app
from simulation_test_pkg.supervisor import submit_batch
from test_configuration import sources, SOURCE


CUSTOM = dict(drone_force=4.8, attraction_force=.12, separation_force=.7,
              following_gain=.2, social_cap=.25)


def freeze(directory, scenario):
    return snapshot(directory, scenario, sources(),
                    lambda *_: SOURCE / 'sjtu_drone_description/worlds/farm_no_animals.world')


def test_force_defaults_are_read_from_xml_and_returned_by_api(tmp_path):
    source = tmp_path / 'local.xml'
    tree = ET.parse(sources()['local_behavior.xml'])
    tree.getroot().set('drone_force', '5.1')
    tree.getroot().set('attraction_force', '0.17')
    tree.write(source)
    templates = dict(sources(), **{'local_behavior.xml': source})
    expected = cow_force_defaults(source).model_dump()
    app = create_app(tmp_path / 'store', manage_worker=False,
                     default_factory=lambda: defaults(templates))
    with TestClient(app) as client:
        result = client.get('/api/defaults').json()
    assert result['cow_forces'] == expected
    assert expected['drone_force'] == 5.1
    assert expected['attraction_force'] == .17


@pytest.mark.parametrize('field', list(CowForces.model_fields))
@pytest.mark.parametrize('value', [-.1, float('nan'), float('inf')])
def test_invalid_force_strengths_are_rejected(field, value):
    with pytest.raises(ValidationError):
        CowForces.model_validate({field: value})


@pytest.mark.parametrize('values', [CUSTOM, dict.fromkeys(CUSTOM, 0.)])
def test_scenario_forces_are_saved_frozen_and_accepted_by_controller(tmp_path, values):
    app = create_app(tmp_path, manage_worker=False)
    scenario = defaults(sources()).model_dump()
    scenario['cow_forces'] = values
    original = {name: path.read_bytes() for name, path in sources().items()}
    with TestClient(app) as client:
        response = client.post('/api/scenarios', json=scenario)
        assert response.status_code == 201, response.text
        saved = response.json()
        assert saved['cow_forces'] == values
        assert client.get('/api/scenarios').json()[0]['cow_forces'] == values
        invalid = dict(scenario, cow_forces=dict(values, drone_force=-1))
        assert client.put('/api/scenarios/' + saved['id'], json=invalid).status_code == 422
    submit_batch(app.state.store, {'items': [{'scenario_id': saved['id']}]}, freeze)
    run = app.state.store.runs()[0]
    directory = app.state.store.run_dir(run['id'])
    manifest = json.loads((directory / 'manifest.json').read_text())
    parsed = load_local_config(directory / 'config/local_behavior.xml')
    assert run['scenario']['cow_forces'] == manifest['scenario']['cow_forces'] == values
    assert {name: getattr(parsed, name) for name in values} == values
    assert parsed.hard_clearance == .03
    assert all(path.read_bytes() == original[name] for name, path in sources().items())


def test_old_scenario_materializes_effective_template_forces(tmp_path):
    templates = tmp_path / 'templates'
    templates.mkdir()
    for name, path in sources().items():
        shutil.copyfile(path, templates / name)
    tree = ET.parse(templates / 'local_behavior.xml')
    tree.getroot().set('drone_force', '1.2')
    tree.write(templates / 'local_behavior.xml')
    inputs = {name: templates / name for name in sources()}
    scenario = defaults(sources()).model_dump()
    scenario.pop('cow_forces')
    app = create_app(tmp_path / 'store', manage_worker=False)
    submit_batch(app.state.store, {'items': [{'scenario': scenario}]},
                 lambda d, s: snapshot(d, s, inputs,
                     lambda *_: SOURCE / 'sjtu_drone_description/worlds/farm_no_animals.world'))
    run = app.state.store.runs()[0]
    manifest = json.loads((app.state.store.run_dir(run['id']) / 'manifest.json').read_text())
    assert run['scenario']['cow_forces'] == manifest['scenario']['cow_forces']
    assert run['scenario']['cow_forces']['drone_force'] == 1.2


@pytest.mark.parametrize('legacy', [False, True])
def test_rerun_preserves_frozen_forces_including_old_recordings(tmp_path, legacy):
    app = create_app(tmp_path, manage_worker=False)
    scenario = defaults(sources()).model_dump()
    scenario['cow_forces'] = CUSTOM
    submit_batch(app.state.store, {'items': [{'scenario': scenario}]}, freeze)
    previous = app.state.store.runs()[0]
    directory = app.state.store.run_dir(previous['id'])
    if legacy:
        old = dict(previous['scenario'])
        old.pop('cow_forces')
        app.state.store.update(previous['id'], {'scenario': old})
        tree = ET.parse(directory / 'config/local_behavior.xml')
        tree.getroot().set('drone_force', '1.2')
        tree.write(directory / 'config/local_behavior.xml')
    frozen = (directory / 'config/local_behavior.xml').read_bytes()
    expected = cow_force_defaults(directory / 'config/local_behavior.xml').model_dump()
    with TestClient(app) as client:
        response = client.post('/api/runs/' + previous['id'] + '/rerun')
        assert response.status_code == 202, response.text
    repeated = next(r for r in app.state.store.runs() if r['id'] != previous['id'])
    assert repeated['scenario']['cow_forces'] == expected
    config = app.state.store.run_dir(repeated['id']) / 'config/local_behavior.xml'
    assert cow_force_defaults(config).model_dump() == expected
    assert (directory / 'config/local_behavior.xml').read_bytes() == frozen
