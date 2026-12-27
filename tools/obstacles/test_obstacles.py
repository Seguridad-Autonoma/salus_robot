from pathlib import Path
import json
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
    def test_default_double_speed_and_explicit_realtime(self):
        for override, expected in ((None, 2), ("1", 1), ("2", 2)):
            env = os.environ.copy()
            env.pop("SALUS_TEST_RTF", None)
            if override:
                env["SALUS_TEST_RTF"] = override
            with tempfile.TemporaryDirectory() as tmp:
                subprocess.run(["python3", "tools/obstacles/fixture.py", "medio", tmp],
                               env=env, check=True)
                self.assertEqual(json.loads((Path(tmp) / "case.json").read_text())["rtf"],
                                 expected)
                world = ET.parse(Path(tmp) / "replay.world")
                self.assertEqual(world.findtext(".//real_time_factor"), str(expected))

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
            # Queue admission must not depend on Shapely.
            # Shadow it so an early geometry import fails deterministically.
            (root/'shapely.py').write_text("raise ImportError('unexpected geometry import')\n")
            with lock.open('w') as held:
                fcntl.flock(held, fcntl.LOCK_EX)
                for cases, expected in [(['libre'], 75), (['libre', 'doble'], 2)]:
                    result = subprocess.run(
                        ['bash', 'tools/obstacles/queue.sh', tmp, str(root/'out'), *cases],
                        env=dict(os.environ, SALUS_ROOT=tmp, SALUS_OBSTACLE_QUICK='true',
                                 PYTHONPATH=tmp),
                        capture_output=True, timeout=5)
                    self.assertEqual(result.returncode, expected, result.stderr)
                self.assertFalse((root/'out').exists())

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

    def test_stop_before_narrow_passage_does_not_credit_a_crossing(self):
        from metrics import narrow_stop
        events = [(2., 'ROUTE_BLOCKED_NEEDS_OPERATOR',
                   {'reason': 'candidate_invalid:clearance_degraded'}, 2.)]
        def check(credits, x=10., end=7., skipped=()):
            return narrow_stop(events, [(end, x, 0., 0., 0.)], [(1., end)],
                               credits, skipped, 20.5)
        self.assertTrue(check([1]))
        self.assertFalse(check([]))
        self.assertFalse(check([1], x=20.))
        self.assertFalse(check([1], end=6.99))
        self.assertFalse(check([1], skipped=(2,)))
        events.append((1., 'WAYPOINT_BYPASS_PREVIEW_STARTED', {'input_index': '1'}, 1.))
        self.assertFalse(check([1]))
        self.assertEqual(classify(case('estrecho'), True, None, False, True, True,
                                  [1], [], False, []), 'fallo de navegación')

    def test_result(self):
        def check(name, blocked=False, still=False):
            return classify(case(name),True,None,False,blocked,still,[],[],False,[])
        self.assertEqual(check('cierre'), 'inconcluso')
        self.assertEqual(check('cierre',True,True), 'éxito')
        self.assertEqual(check('retirada',True), 'inconcluso')

    def test_reentry_pair(self):
        a, b = (case('reingreso_wp2_'+k) for k in ('libre', 'camion'))
        for key in ('start', 'route', 'edges', 'seed', 'finish', 'profile'):
            self.assertEqual(a[key], b[key])
        self.assertEqual(b['labels'][2:6], ['Punto 2','Punto 3','Punto 4','Punto 5'])
        for variant in ('camion', 'retraido', 'cara', 'extremo'):
            x,y,l,w = case('reingreso_wp2_'+variant)['boxes'][0]
            self.assertEqual([i for i,(a,b) in enumerate(case('reingreso_wp2_libre')['route'])
                              if abs(a-x)<l/2 and abs(b-y)<w/2], [2])

    def test_return_barrier(self):
        c = case('reingreso_wp2_cara_cierre')
        a = case('reingreso_wp2_cara')
        self.assertEqual(c['limit_s'], 320)
        for k in ('route', 'edges', 'boxes', 'seed'):
            self.assertEqual(a[k], c[k])
        self.assertEqual(active(c, 1, None), active(a, 1, None))
        self.assertEqual(active(c, 1, 2), active(a, 1, None))
        self.assertEqual(active(c, 2, 2), active(a, 1, None)+[c['barrier']])
        x,y,l,w = c['barrier']
        self.assertLess(c['route'][5][0], x-l/2)
        self.assertGreater(min(a[0] for a in c['route'][3:5]), x+l/2+5)
        self.assertEqual([y-w/2, y+w/2], [-22, 13])

    def test_return_verdict(self):
        from reentry import verdict
        c = case('reingreso_wp2_cara_cierre')
        info = dict(bypass=True, occupied=1, skipped_at=3, wp2=4, wall_created=5,
                    wall_scan=6, operator_at=8, intervention=True, crossed=False,
                    chunks=[dict(t=2, indices=[3,4,5])])
        def score(**changes):
            return verdict(c, dict(info, **changes), [1,3,4], True, False, [8], True, [2])
        self.assertEqual(score(), 'éxito')
        self.assertEqual(score(chunks=[dict(t=2, indices=[3])]), 'inconcluso')
        self.assertEqual(score(wall_created=2), 'inconcluso')
        self.assertEqual(score(wall_scan=None), 'instrumentación')
        self.assertEqual(score(intervention=False), 'inconcluso')
        self.assertEqual(score(crossed=True), 'fallo de navegación')

    def test_reentry_progress(self):
        from reentry import verdict
        c = case('reingreso_wp2_camion')
        def score(ok, ids, skip, overlap=False):
            info = dict(bypass=ok, intervention=False)
            return verdict(c, info, ids, True, overlap, [], False, skip)
        self.assertEqual(score(False,[1,2,3,4,5],[]),'inconcluso')
        self.assertEqual(score(True,[1,3],[2]),'inconcluso')
        self.assertEqual(score(True,[1,3,4,5],[2]),'éxito')
        self.assertEqual(score(True,[1,3,4,5],[2],True),'fallo de navegación')
        self.assertEqual(score(False,[1,3,4,5],[3,5]),'fallo de navegación')
        c = case('reingreso_wp2_cierre')
        self.assertEqual(score(False,[],[]),'inconcluso')
        self.assertEqual(verdict(c, {}, [], True, False, [1], True, []),'éxito')

    def test_reentry_orientation_and_causality(self):
        from reentry import summarize
        c = case('reingreso_wp2_camion')
        events = [(t, 'ROUTE_CHECKPOINT_'+k, dict(input_index=i, reason_code='WAYPOINT_OCCUPIED'), t)
                  for t,k,i in [(1,'OCCUPIED','2'),(2,'SKIPPED','2'),(4,'REACHED','3')]]
        rows = [(1,0,'notice','bt','SALUS_PLAN reason=PLANNER_U_TURN'),
                (3,0,'chunk_path',[c['route'][3]]),
                (4,0,'controller_plan',3.0), (5,0,'wp3',4.5,5.625),
                (6,0,'notice','bt','SALUS_PLAN reason=PLANNER_U_TURN')]
        r = summarize(c,events,rows,[1,3],[2],[(4,74.59,-8.73,0,0)],[])
        self.assertTrue(r['singleton'] and r['bypass'])
        self.assertEqual(r['rejected_uturn'],1)
        self.assertFalse(r['plans_wp3'][0]['loaded'])
        self.assertEqual(r['plans_wp3'][0]['map_deg'],-84.375)
        self.assertEqual(r['wp2_pose'],[0.,0.,-90.,0])
        self.assertFalse(summarize(c,events[1:],rows,[1,3],[2],[(4,0,0,0,0)],[])['bypass'])

    def test_wp1_transit_requires_new_evidence_and_protected_successor(self):
        from reentry import summarize, verdict
        c = case('reingreso_wp2_camion')
        cause = 'PERSISTENT_APPROACH_BLOCKED'
        def visit(reason):
            return dict(input_index='2', next_input_index='3', reason_code=reason,
                        path_health_reason='path_healthy', path_health_state='0')
        events = [(t,k,d,t) for t,k,d in [
            (1,'GOAL_RESULT_ABORTED',dict(failure_code='NO_VALID_PATH')),
            (3,'WAYPOINT_BYPASS_PREVIEW_STARTED',visit('NO_VALID_PATH')),
            (3.1,'ROUTE_CHUNK_DISPATCHED',dict(input_indices='[3]', yaws_deg='[30]')),
            (4,'COLLISION_HOLD_RELEASED',dict(waypoint_hold_id='hold')),
            (4,'WAYPOINT_BYPASS_PREVIEW_ACCEPTED',visit(cause)),
            (9,'ROUTE_CHECKPOINT_SKIPPED',visit(cause)),
            (9,'ROUTE_CHECKPOINT_REACHED',dict(input_index='3'))]]
        rows = [(2.9,0,'wp1_approach',2.8,True), (3.2,0,'final',0,100,3),
                (3.5,0,'health','path_healthy',.1)]
        def score(e=events, r=rows, scene=c):
            ids=[1,3,4,5]
            info = summarize(scene,e,r,ids,[2],[(9,74.59,-8.73,0,0)],[])
            self.assertFalse(info['bypass'])
            return verdict(scene,info,ids,True,False,[],False,[2])
        self.assertEqual(score(),'éxito')
        for i in range(len(events)):
            self.assertEqual(score(e=events[:i]+events[i+1:]),'fallo de navegación')
        for i in range(len(rows)):
            self.assertEqual(score(r=rows[:i]+rows[i+1:]),'fallo de navegación')
        for bad in [(2.9,0,'wp1_approach',.9,True),(2.9,0,'wp1_approach',2.8,False)]:
            self.assertEqual(score(r=[bad]+rows[1:]),'fallo de navegación')
        self.assertEqual(score(scene=case('reingreso_wp2_cara')),'fallo de navegación')
