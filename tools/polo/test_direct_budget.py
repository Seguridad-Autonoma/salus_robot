"""Exercise the shared launch helper without starting ROS nodes."""
from pathlib import Path
import runpy
import unittest

import yaml


class DirectBudget(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        nav = Path(__file__).resolve().parents[2] / "src/salus_navigation"
        cls.direct = staticmethod(runpy.run_path(
            str(nav / "launch/navigation_core_sim.launch.py"))["_direct_settings"])
        cls.real = staticmethod(runpy.run_path(
            str(nav / "launch/navigation_core_real.launch.py"))["_direct_settings"])
        cls.config = nav / "config/nav2_core_real.yaml"

    def setUp(self):
        self.params = yaml.safe_load(self.config.read_text())["planner_server"]["ros__parameters"]

    def test_field_profile_limits_only_direct_search(self):
        for configure in (self.direct, self.real):
            expected = dict(self.params["GridBased"], max_planning_time=0.5)
            self.assertEqual(configure(self.params), expected)
            self.assertEqual(self.params["GridBased"]["max_planning_time"], 6.0)

    def test_sim_profiles_match_the_field_budget(self):
        for name in ("nav2_core_sim.yaml", "nav2_core_no_obstacles_sim.yaml"):
            with self.subTest(name=name):
                sim = yaml.safe_load(self.config.with_name(name).read_text())
                params = sim["planner_server"]["ros__parameters"]
                self.assertEqual(self.direct(params)["max_planning_time"], 0.5)
                self.assertEqual(params["GridBased"]["max_planning_time"], 6.0)

    def test_unconfigured_profile_inherits_grid(self):
        self.params.pop("DirectCandidate", None)
        self.assertEqual(self.direct(self.params)["max_planning_time"], 6.0)

    def test_only_direct_budget_changes(self):
        expected = self.direct(self.params)
        expected["max_planning_time"] = 1.25
        self.params["DirectCandidate"] = {"max_planning_time": 1.25}
        self.assertEqual(self.direct(self.params), expected)
        self.assertEqual(self.params["GridBased"]["max_planning_time"], 6.0)

    def test_invalid_budget(self):
        for value in (0.0, -1.0, float("nan"), float("inf"), True, "0.5", 7.0):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.params["DirectCandidate"] = {"max_planning_time": value}
                self.direct(self.params)
