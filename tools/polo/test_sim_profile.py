"""Verify the isolated launcher without opening Gazebo or starting Docker."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class SimulationProfile(unittest.TestCase):
    def launch_args(self, *, profile='', speed='', factor=''):
        with tempfile.TemporaryDirectory() as temp:
            world = Path(temp) / 'test.world'
            world.write_text('<physics><real_time_factor>1.0</real_time_factor></physics>')
            result = subprocess.run(
                ['bash', '-euc', """
                source tools/polo/dds_profile.sh
                polo_set_trial_speed "$1" "$2"
                printf '%s\\n' "${polo_dds_args[@]}"
                """, 'test', str(world), factor],
                cwd=ROOT, text=True, capture_output=True,
                env=dict(os.environ, SALUS_POLO_DDS=profile, SALUS_POLO_SPEED=speed),
            )
            return result, world.read_text()

    def test_default(self):
        result, world = self.launch_args()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('RMW_IMPLEMENTATION=rmw_cyclonedds_cpp', result.stdout)
        self.assertIn('CYCLONEDDS_URI=file:///ros2_ws/tools/polo/cyclone_loopback.xml', result.stdout)
        self.assertNotIn('FASTRTPS', result.stdout)
        self.assertIn('<real_time_factor>2<', world)

    def test_explicit_fastdds(self):
        for profile in ('udp', 'udp4m', 'shm'):
            result, world = self.launch_args(profile=profile, speed='1')
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('RMW_IMPLEMENTATION=rmw_fastrtps_cpp', result.stdout)
            self.assertIn(f'fastdds_{profile}.xml', result.stdout)
            self.assertNotIn('CYCLONEDDS_URI', result.stdout)
            self.assertIn('<real_time_factor>1<', world)

    def test_positional_factor_wins(self):
        result, world = self.launch_args(profile='cyclone', speed='1', factor='1.5')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('<real_time_factor>1.5<', world)

    def test_invalid_settings_do_not_modify_world(self):
        for options in ({'profile': 'typo'}, {'speed': '4'}):
            result, world = self.launch_args(**options)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('<real_time_factor>1.0<', world)
