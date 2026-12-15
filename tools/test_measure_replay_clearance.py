"""Geometry checks for sampled offline clearance measurements."""
import tempfile
import unittest
from pathlib import Path

from measure_replay_clearance import measure


class ClearanceMeasurementTest(unittest.TestCase):
    def _measure(self, obstacle_column):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            grid = bytearray(40 * 40)
            grid[20 * 40 + obstacle_column] = 254
            (directory / 'map.bin').write_bytes(grid)
            case = {'cost_file': 'map.bin', 'map': {'width': 40, 'height': 40,
                    'resolution': .25, 'origin_x': 0., 'origin_y': 0.}}
            result = {'segments': [{'points': [[.125, 5.125, 0], [.165, 5.125, 0]]}]}
            return measure(case, result, directory)

    def test_distance_to_center_and_near_cell_edge(self):
        result = self._measure(12)
        self.assertAlmostEqual(result['center_m'], 1.91)
        self.assertAlmostEqual(result['cell_edge_m'], 1.785)

    def test_detects_overlap_between_rectangle_and_cell(self):
        result = self._measure(4)
        self.assertEqual(result['cell_edge_m'], 0)


if __name__ == '__main__':
    unittest.main()
