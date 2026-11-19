import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('lab_display', Path(__file__).parents[1] / 'lab_display.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def record(number, cookie=b'fixture-cookie', family=256):
    fields = (b'host', number, b'MIT-MAGIC-COOKIE-1', cookie)
    return struct.pack('!H', family) + b''.join(struct.pack('!H', len(v)) + v for v in fields)


class DesktopTests(unittest.TestCase):
    def test_selects_display_and_uses_container_independent_family(self):
        result = module.desktop_authority(record(b'1') + record(b'0'), ':0')
        self.assertEqual(result[:4], b'\xff\xff\0\0')
        self.assertEqual(result.count(b'fixture-cookie'), 1)

    def test_wayland_empty_display_number_is_supported(self):
        self.assertIn(b'fixture-cookie', module.desktop_authority(record(b''), ':0'))

    def test_wrong_display_and_truncated_records_are_rejected(self):
        for data in (record(b'1'), record(b'0')[:-1], b'\0'):
            with self.assertRaises(ValueError):
                module.desktop_authority(data, ':0')

    def test_cookie_rotation_updates_shared_file_privately(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / 'host-cookie'
            environment = {'DISPLAY': ':0', 'XAUTHORITY': str(source)}
            source.write_bytes(record(b'', b'old-cookie'))
            self.assertTrue(module.refresh(root, environment))
            shared = root / '.lab-display/Xauthority'
            self.assertEqual(shared.stat().st_mode & 0o777, 0o600)
            source.write_bytes(record(b'', b'new-cookie'))
            self.assertTrue(module.refresh(root, environment))
            self.assertIn(b'new-cookie', shared.read_bytes())
            self.assertNotIn(b'old-cookie', shared.read_bytes())
            self.assertEqual(json.loads(shared.with_name('display.json').read_text()), {'display': ':0'})

    def test_no_desktop_keeps_headless_startup_available(self):
        with tempfile.TemporaryDirectory() as temporary:
            self.assertFalse(module.refresh(temporary, {}))
            self.assertFalse((Path(temporary) / '.lab-display').exists())
