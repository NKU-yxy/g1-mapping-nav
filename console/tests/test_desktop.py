"""Offline checks of the desktop console on Windows, macOS and Linux. No robot, no SSH."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest
import urllib.error
import urllib.request

DESKTOP = Path(__file__).resolve().parents[1]/'desktop'
ROOM = Path(__file__).resolve().parents[2]/'maps/room_301'
sys.path.insert(0, str(DESKTOP))

import g1  # noqa: E402
import payload  # noqa: E402
import pc2_connection as pc2  # noqa: E402
import settings  # noqa: E402
from map_library import MapLibrary  # noqa: E402
from PIL import Image  # noqa: E402

URL = 'http://127.0.0.1:18768'


class SettingsTests(unittest.TestCase):
    def test_defaults_file_and_environment(self):
        with tempfile.TemporaryDirectory() as tmp:
            ini = Path(tmp)/'config.ini'
            self.assertEqual(settings.load(ini, {})['bind_address'], '')
            ini.write_text('[robot]\nhost = me@10.0.0.2\nbind_address = 10.0.0.9\n', encoding='utf-8-sig')
            self.assertEqual(settings.load(ini, {})['host'], 'me@10.0.0.2')
            self.assertEqual(settings.load(ini, {'G1_HOST': 'you@g1.local'})['host'], 'you@g1.local')

    def test_values_that_could_become_ssh_options_are_refused(self):
        for env in ({'G1_HOST': '-oProxyCommand=x'}, {'G1_HOST': 'a@b;reboot'}, {'G1_BIND_ADDRESS': '1.2.3.4 -v'}):
            with self.assertRaises(ValueError):
                settings.load(Path('missing.ini'), env)

    def test_data_directory_per_system(self):
        home = Path('/home/me')
        self.assertEqual(settings.data_dir('darwin', {}, home), home/'Library/Application Support'/settings.APP)
        self.assertEqual(settings.data_dir('linux', {}, home), home/'.local/share'/settings.APP)
        self.assertEqual(settings.data_dir('win32', {'LOCALAPPDATA': 'X'}, home), Path('X')/settings.APP)


class PayloadTests(unittest.TestCase):
    def test_reproducible_and_code_only(self):
        ident, data = payload.build()
        self.assertEqual(ident, payload.build()[0])
        with tarfile.open(fileobj=io.BytesIO(data)) as tar:
            names = tar.getnames()
            self.assertEqual(tar.getmember('./start.sh').mode, 0o755)
        self.assertIn('./sensors.py', names)
        self.assertFalse([n for n in names if n.endswith(('.png', '.bin', '.csv', '.pcd', '.jpg', '.log'))])

    def test_windows_line_endings_never_reach_the_robot(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp)/'start.sh').write_bytes(b'#!/bin/bash\r\n')
            with self.assertRaises(ValueError):
                payload.build(Path(tmp))


class CommandTests(unittest.TestCase):
    def test_bind_address_is_optional(self):
        old = pc2.CONFIG['bind_address']
        try:
            pc2.CONFIG['bind_address'] = ''
            self.assertNotIn('BindAddress=', ' '.join(pc2.options()))
            pc2.CONFIG['bind_address'] = '10.0.0.9'
            self.assertIn('BindAddress=10.0.0.9', pc2.options())
        finally:
            pc2.CONFIG['bind_address'] = old

    def test_stop_needs_no_map_and_no_third_party_package(self):
        calls = []
        saved = g1.connection, g1.subprocess.run, pc2.install_code
        try:
            g1.connection = lambda: pc2
            pc2.install_code = lambda: '/remote/code'
            g1.subprocess.run = lambda args, **kw: calls.append(args) or subprocess.CompletedProcess(args, 0)
            self.assertEqual(g1.remote('stop'), 0)
        finally:
            g1.connection, g1.subprocess.run, pc2.install_code = saved
        self.assertEqual(calls[0][-1], 'bash /remote/code/start.sh stop')
        code = ('import sys; sys.path.insert(0, sys.argv[1]); import g1, pc2_connection; '
                'sys.exit(any(m in sys.modules for m in ("numpy", "PIL", "yaml")))')
        self.assertEqual(subprocess.run([sys.executable, '-c', code, str(DESKTOP)]).returncode, 0)


class MapLibraryTests(unittest.TestCase):
    def test_import_twice_and_unknown_selection(self):
        with tempfile.TemporaryDirectory() as tmp:
            library = MapLibrary(DESKTOP, Path(tmp))
            bundled = library.active()
            self.assertTrue(library.metadata(bundled)['bundled'])
            other = MapLibrary(Path(tmp)/'none', Path(tmp)/'b')
            files = dict(cloud=ROOM/'map.pcd', yaml=ROOM/'map.yaml', image=ROOM/'map.pgm', name='301 办公室')
            first = other.add(files)
            self.assertEqual(first['id'], other.add(files)['id'])
            self.assertFalse(first['bundled'])
            # Same map as the bundled package. Compare pixels: PNG bytes depend on the Pillow version.
            a, b = other.directory(first['id']), library.directory(bundled)
            for name in ('map3d.bin', 'map.pcd'):
                self.assertEqual((a/name).read_bytes(), (b/name).read_bytes())
            with Image.open(a/'occupancy.png') as x, Image.open(b/'occupancy.png') as y:
                self.assertEqual(x.tobytes(), y.tobytes())
            library.selection.write_text(json.dumps({'id': 'corridor'}))
            self.assertEqual(library.active(), bundled)


class ServerTests(unittest.TestCase):
    """Start the real console and use it the way the page does."""
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        env = dict(os.environ, G1_MAP_LIBRARY=self.tmp.name)
        self.p = subprocess.Popen([sys.executable, '-u', str(DESKTOP/'desktop.py'), '--no-browser'], env=env)
        for _ in range(100):
            try:
                self.get('/maps'); return
            except OSError:
                time.sleep(.1)
        self.fail('console did not start')

    def tearDown(self):
        self.p.terminate(); self.p.wait(10); self.tmp.cleanup()

    def get(self, path):
        with urllib.request.urlopen(URL+path, timeout=3) as r:
            return r.read()

    def post(self, path, data, **headers):
        headers = {'Content-Type': 'application/json', 'Origin': URL, 'X-G1-Operator': '1', **headers}
        try:
            with urllib.request.urlopen(urllib.request.Request(URL+path, json.dumps(data).encode(), headers), timeout=5) as r:
                return r.status, r.read().decode()
        except urllib.error.HTTPError as e:
            return e.code, e.read().decode()

    def test_offline_use(self):
        ident = json.loads(self.get('/maps'))['active']
        self.assertIn('G1', self.get('/').decode())
        self.assertTrue(self.get('/map.png').startswith(b'\x89PNG'))
        self.assertEqual(len(self.get('/map3d.bin')) % 12, 0)
        self.assertGreater(len(self.get('/cloud3d.js')), 1000)
        self.assertFalse(json.loads(self.get('/state'))['connected'])
        self.assertTrue(json.loads(self.get('/maps'))['maps'][0]['bundled'])
        self.assertEqual(self.post('/start', {'map_id': ident})[0], 400)
        self.assertEqual(self.post('/stop', {}, Origin='http://evil.example')[0], 403)


if __name__ == '__main__':
    unittest.main()
