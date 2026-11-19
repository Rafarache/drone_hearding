"""Display access must be checked before starting Gazebo cameras."""
import subprocess
from unittest.mock import Mock

import pytest

from simulation_test_pkg.worker import display_available


def test_missing_display_skips_probe(monkeypatch):
    probe = Mock()
    monkeypatch.setattr(subprocess, 'run', probe)
    assert not display_available({}, None)
    probe.assert_not_called()


@pytest.mark.parametrize('returncode,available', [(0, True), (1, False)])
def test_display_checks_connection_and_authentication(monkeypatch, returncode, available):
    probe = Mock(return_value=subprocess.CompletedProcess([], returncode))
    monkeypatch.setattr(subprocess, 'run', probe)
    environment = {'DISPLAY': ':0', 'XAUTHORITY': '/stale-cookie'}
    assert display_available(environment, None) is available
    assert probe.call_args.kwargs['env'] == environment
    assert probe.call_args.kwargs['timeout'] == 3


@pytest.mark.parametrize('error', [OSError('missing Xlib'), subprocess.TimeoutExpired('probe', 3)])
def test_unresponsive_display_is_unavailable(monkeypatch, error):
    monkeypatch.setattr(subprocess, 'run', Mock(side_effect=error))
    assert not display_available({'DISPLAY': ':0'}, None)


def test_worker_reads_current_host_display_instead_of_container_login(tmp_path):
    import json
    from simulation_test_pkg.worker import desktop_environment
    path = tmp_path / 'display.json'
    path.write_text(json.dumps({'display': ':1'}))
    path.with_name('Xauthority').write_bytes(b'fixture')
    original = {'DISPLAY': ':0', 'XAUTHORITY': '/stale-cookie', 'ROS_DOMAIN_ID': '11'}
    result = desktop_environment(original, path)
    assert result['DISPLAY'] == ':1'
    assert result['XAUTHORITY'] == str(path.with_name('Xauthority'))
    assert result['ROS_DOMAIN_ID'] == '11'
    assert original['DISPLAY'] == ':0'


def test_worker_preserves_environment_without_refresh_config(tmp_path):
    from simulation_test_pkg.worker import desktop_environment
    original = {'DISPLAY': ':0'}
    assert desktop_environment(original, tmp_path / 'missing.json') == original
