from pathlib import Path
import tempfile
import subprocess
import os
import fcntl
import runpy
import io
from unittest.mock import patch
import unittest
import xml.etree.ElementTree as ET

from fixture import MATRIX, case, prepare
from metrics import bypass_timing, first_return, matched, envelope, active, classify, fire, footprint, stops


class Tests(unittest.TestCase):
    def test_queue_requires_existing_lock(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / 'reports'
            run = subprocess.run(
                ['bash', 'tools/nav_eval.sh', 'obstacles', tmp, str(target), 'libre'],
                env=dict(os.environ, SALUS_ROOT=tmp), capture_output=True, text=True)
            self.assertEqual(run.returncode, 2)
            self.assertIn('lock compartido', run.stderr)
            self.assertFalse(target.exists())
            self.assertEqual(list(Path(tmp).iterdir()), [])

    def test_quick_yields_occupied_queue_without_creating_a_trial(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            lock = root/'artifacts/pr-opt-20261217/trace391-cyclone/serial.lock'
            lock.parent.mkdir(parents=True)
            (root/'install').mkdir()
            for name in ('polo.commit', 'polo.image'):
                (root/name).write_text('fixture')
            with lock.open('w') as held:
                fcntl.flock(held, fcntl.LOCK_EX)
                for cases, expected in [(['libre'], 75), (['libre', 'doble'], 2)]:
                    result = subprocess.run(
                        ['bash', 'tools/obstacles/queue.sh', tmp, str(root/'out'), *cases],
                        env=dict(os.environ, SALUS_ROOT=tmp, SALUS_OBSTACLE_QUICK='true'),
                        capture_output=True, timeout=5)
                    self.assertEqual(result.returncode, expected, result.stderr)
                self.assertFalse(list((root/'out').glob('*/case.json')))

    def test_quick_watch_ends_at_sixty_wall_seconds(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp)/'case.json').write_text('{}')
            for mode, seconds, expected in [('true', 60, 'quick_timeout'),
                                             ('queued', 60, 'quick_timeout'),
                                             ('false', 600, 'wall_timeout')]:
                with patch('sys.argv', ['watch.py', tmp, 'unused', mode]), \
                        patch('time.monotonic', side_effect=[0, seconds - 1, seconds - .5, seconds]), \
                        patch('time.sleep'), patch('subprocess.check_output', return_value=b'true') as inspect, \
                        patch('sys.stdout', new_callable=io.StringIO) as output:
                    runpy.run_path('tools/obstacles/watch.py')
                    inspect.assert_called_once()
                    self.assertEqual(output.getvalue().strip(), expected)

    def test_world(self):
        with tempfile.TemporaryDirectory() as d:
            for name in MATRIX['cases']:
                prepare(case(name), Path(d))
                root = ET.parse(Path(d)/'replay.world')
                for m in root.findall('.//model')[1:]:
                    self.assertEqual(m.findtext('.//visual/geometry/box/size'),
                                     m.findtext('.//collision/geometry/box/size'))

    def test_corner(self):
        self.assertAlmostEqual(footprint(0,0,1.57079632679)[2][1], 1.10)
        self.assertAlmostEqual(footprint(0,0,0)[0][0], -.17)

    def test_gap(self):
        self.assertEqual(stops([(t,0,0,0,0) for t in [0,.2,.4,.6,2]]), [(0,.6)])

    def test_event(self):
        self.assertFalse(fire('adopted_successor', 20, False))
        self.assertTrue(fire('adopted_successor', 20, True))
        self.assertFalse(fire('x12', 11.9, True))
        self.assertEqual(len(active(case('retirada'), 5, 6)),3)
        self.assertEqual(len(active(case('retirada'), 6, 6)),2)

    def test_preview_sync(self):
        self.assertTrue(matched(29.42,31.72,30.19,31.72,(48.875,-.125),(49,0)))
        self.assertFalse(matched(29.42,31.72,28,31.72,(48.875,-.125),(49,0)))
        self.assertFalse(matched(29.42,None,30,31.72,(48.875,-.125),(49,0)))
        self.assertFalse(matched(29.42,31.72,30,31.72,(30,0),(49,0)))

    def test_wheel_overhang(self):
        self.assertGreater(envelope(0,0,0)[2][1], .375+.24*.5+.08*.866)
        self.assertGreater(envelope(0,0,0)[2][0], .94+(.24**2+.08**2)**.5)

    def test_sensor_time(self):
        scan = [(1.05,1.,'base_footprint',[(0,5)]*3)]
        self.assertIsNone(first_return(case('medio'),[(1.01,14,0,0,1)],scan,None))
        self.assertEqual(first_return(case('medio'),[(.98,14,0,0,1)],scan,None),1.05)
        self.assertIsNone(first_return(case('repentino'),[(.98,19,0,0,1)],scan,2.))

    def test_bypass_timing(self):
        def event(index, action, stamp):
            return (stamp+.2, 'ROUTE_CHECKPOINT_'+action, {'input_index':index}, stamp)
        events = [event('2','OCCUPIED',3), event('3','SKIPPED',4)]
        self.assertIsNone(bypass_timing(events))
        self.assertIsNone(bypass_timing(events+[event('2','SKIPPED',2)]))
        self.assertAlmostEqual(bypass_timing(events+[event('2','SKIPPED',10.5)]),7.5)

    def test_turn(self):
        clear, loaded = case('esquina_libre'), case('esquina_remolque')
        self.assertEqual(clear['route'], loaded['route'])
        self.assertEqual(clear['edges'], loaded['edges'])
        x,y,l,w = loaded['boxes'][0]
        self.assertEqual([abs(a-x)<l/2 and abs(b-y)<w/2 for a,b in loaded['route'][:4]],
                         [False,False,True,False])
        def score(c,credits,skip):
            return classify(c,True,None,False,False,False,credits,skip,False,[])
        self.assertEqual(score(clear,[1,2,3],[]),'éxito')
        self.assertEqual(score(loaded,[1,2,3],[]),'fallo de navegación')
        self.assertEqual(score(loaded,[1,3],[2]),'éxito')
        self.assertNotEqual(score(loaded,[1,3],[]),'éxito')

    def test_result(self):
        def check(name, blocked=False, still=False):
            return classify(case(name),True,None,False,blocked,still,[],[],False,[])
        self.assertEqual(check('cierre'), 'inconcluso')
        self.assertEqual(check('cierre',True,True), 'éxito')
        self.assertEqual(check('retirada',True), 'inconcluso')
