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
