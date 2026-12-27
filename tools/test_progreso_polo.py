"""Pruebas del panel sin lanzar GTK, ROS ni Gazebo."""
import json
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import tempfile
import unittest

TOOLS = Path(__file__).resolve().parent
snapshot = runpy.run_path(str(TOOLS / 'progreso-polo.py'))['snapshot']


class Panel(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def test_direct_queue_only_counts_its_own_cases(self):
        for name in ('anterior', 'primero', 'segundo'):
            folder = self.root / name
            folder.mkdir()
            (folder / 'case.json').write_text(json.dumps(dict(id=name, finish=3, rtf=1)))
            if name != 'segundo':
                (folder / 'result.json').write_text('{"result":"éxito"}')
        manifest = self.root / 'primero/queue.txt'
        manifest.write_text('primero\nsegundo\n')
        task = (manifest, os.getpid(), 2)
        _, title, stage, _, done, total, _, closed = snapshot(self.root, queue=task)
        self.assertEqual((title, stage, done, total, closed),
                         ('Segundo  ·  1×', 'Esperando turno', 1, 2, False))
        self.assertEqual(snapshot(self.root, queue=(manifest, 0, 2))[1], 'Campaña interrumpida')
        (self.root / 'segundo/result.json').write_text('{"result":"inconcluso"}')
        self.assertEqual(snapshot(self.root, queue=task)[4:],
                         (2, 2, '1 aprobado   ·   1 a revisar', True))

    def test_campaign_opens_once_and_propagates_exit_status(self):
        tools = self.root / 'tools'
        (tools / 'obstacles').mkdir(parents=True)
        (tools / 'obstacles/campaign.py').touch()
        shutil.copy(TOOLS / 'campana-polo.sh', tools)
        viewer = tools / 'abrir-progreso-polo.sh'
        viewer.write_text('#!/bin/bash\necho "$1" >> "$SALUS_ROOT/windows"\nexit 2\n')
        viewer.chmod(0o755)
        campaign = self.root / 'artifacts/campanas-polo/quick-test'
        campaign.mkdir(parents=True)
        (tools / 'nav_eval.sh').write_text(
            '[[ $SALUS_POLO_DISPLAY == false ]] || exit 3\n'
            'echo plan\n[[ $* == *--plan* ]] && exit 0\n'
            f'echo "{campaign}"\necho "{campaign}/index.html"\nexit 1\n')
        def run(*args):
            return subprocess.run(['bash', tools / 'campana-polo.sh', *args],
                                  env=dict(os.environ, POLO_REPO=str(self.root), SALUS_ROOT=str(self.root)),
                                  text=True, capture_output=True)
        self.assertEqual(run('quick', '--plan').returncode, 0)
        self.assertFalse((self.root / 'windows').exists())
        actual = run()
        self.assertEqual(actual.returncode, 1)
        self.assertEqual(actual.stdout.splitlines(), ['plan', str(campaign), str(campaign/'index.html')])
        self.assertEqual((self.root / 'windows').read_text().splitlines(), [str(campaign)])


if __name__ == '__main__':
    unittest.main()
