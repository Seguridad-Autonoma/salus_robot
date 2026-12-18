#!/usr/bin/env python3
import contextlib
import io
import json
import sys
import unittest
from unittest import mock

from tools.ci_select_smokes import ALL_SMOKES, classify, main, outputs
from tools.smoke_registry import ids


FAST_GATE = {
    "control",
    "localization_canonical",
    "sensor_selection",
    "safety",
    "integration",
    "navigation_canonical",
}
HEAVY_SMOKES = {
    "motion",
    "localization",
    "lidar",
    "navigation",
    "navigation_no_obstacles",
    "zones",
    "routes",
    "patrol_battery",
    "snapshot",
}


class ChangeAwareCiSelectionTest(unittest.TestCase):
    def assert_smokes(self, path, expected):
        selection = classify([path], context="main")
        self.assertFalse(selection.full_ci, selection.reasons)
        self.assertEqual(set(selection.smokes), set(expected))

    def test_docs_only_uses_fast_gate_only(self):
        selection = classify(["docs/smoke-testing.md", "README.md"])
        self.assertEqual(selection.classification, "ESSENTIAL")
        self.assertFalse(selection.full_ci)
        self.assertEqual(selection.smokes, frozenset())

    def test_pr_limits_scenarios_and_main_preserves_all_six(self):
        self.assertEqual(set(ids(participation="pr")), {"safety", "integration"})
        self.assertEqual(set(ids(participation="main")), FAST_GATE)
        self.assertEqual(set(ALL_SMOKES), {"safety", "integration"})

    def test_full_context_preserves_heavy_scenarios(self):
        selection = classify([], context="full")
        self.assertTrue(selection.full_ci)
        self.assertEqual(set(selection.smokes), set(ids(participation="full")))
        self.assertTrue(HEAVY_SMOKES.issubset(selection.smokes))

    def test_targeted_main_selection_uses_main_universe(self):
        selection = classify(
            ["src/salus_navigation/salus_navigation/route_executor.py"],
            context="main",
        )
        self.assertEqual(
            set(selection.smokes),
            {"safety", "integration", "navigation_canonical"},
        )

    def test_control_only(self):
        self.assert_smokes(
            "src/salus_control/salus_control/controller.py",
            {"control", "safety", "integration"},
        )

    def test_localization_only(self):
        self.assert_smokes(
            "src/salus_localization/salus_localization/odometry.py",
            {
                "localization_canonical",
                "sensor_selection",
                "integration",
                "navigation_canonical",
            },
        )

    def test_navigation_only(self):
        self.assert_smokes(
            "src/salus_navigation/salus_navigation/route_executor.py",
            {
                "safety",
                "integration",
                "navigation_canonical",
            },
        )

    def test_web_only(self):
        self.assert_smokes(
            "src/salus_web/salus_web/bridge.py",
            {"integration"},
        )

    def test_interfaces_force_full(self):
        selection = classify(["src/salus_interfaces/msg/VehicleCommand.msg"])
        self.assertTrue(selection.full_ci)
        self.assertEqual(set(selection.smokes), set(ALL_SMOKES))

    def test_bringup_forces_full(self):
        self.assertTrue(classify(["src/salus_bringup/launch/integration_sim.launch.py"]).full_ci)

    def test_docker_workflow_and_common_tooling_force_full(self):
        for path in (
            "Dockerfile",
            "Dockerfile.real",
            ".github/workflows/ci.yml",
            "tools/run_smoke.sh",
            "entrypoint.sh",
            "docs/package-map.yaml",
        ):
            with self.subTest(path=path):
                self.assertTrue(classify([path]).full_ci)

    def test_unknown_path_falls_back_to_full(self):
        selection = classify(["config/new-runtime-boundary.yaml"])
        self.assertTrue(selection.full_ci)
        self.assertIn("unclassified path", " ".join(selection.reasons))

    def test_perception_runs_lidar_and_navigation_contracts(self):
        self.assert_smokes(
            "src/salus_perception/salus_perception/cloud_normalizer.py",
            {"integration", "navigation_canonical"},
        )

    def test_navigation_bt_runs_navigation_missions(self):
        selection = classify(["src/salus_navigation_bt/src/path_health_condition.cpp"], context="main")
        self.assertFalse(selection.full_ci)
        self.assertTrue(selection.run_navigation_missions)
        self.assertIn("navigation_canonical", selection.smokes)
        self.assertNotIn("web_cockpit", selection.smokes)

    def test_evaluation_has_no_owned_runtime_smoke(self):
        selection = classify(["src/salus_evaluation/salus_evaluation/report.py"])
        self.assertEqual(selection.classification, "ESSENTIAL")
        self.assertFalse(selection.run_simulation_core)
        self.assertFalse(selection.run_navigation_missions)

    def test_any_full_boundary_dominates_targeted_paths(self):
        selection = classify(
            [
                "src/salus_control/salus_control/controller.py",
                "src/salus_interfaces/msg/VehicleCommand.msg",
            ]
        )
        self.assertTrue(selection.full_ci)
        self.assertEqual(set(selection.smokes), set(ALL_SMOKES))

    def test_empty_change_set_falls_back_to_full(self):
        self.assertTrue(classify([]).full_ci)

    def test_pr_full_fallback_does_not_use_full_universe(self):
        selection = classify(["src/salus_interfaces/msg/VehicleCommand.msg"])
        self.assertEqual(set(selection.smokes), {"safety", "integration"})
        self.assertTrue(HEAVY_SMOKES.isdisjoint(selection.smokes))

    def test_main_full_fallback_uses_main_universe(self):
        selection = classify(
            ["src/salus_interfaces/msg/VehicleCommand.msg"],
            context="main",
        )
        self.assertEqual(set(selection.smokes), FAST_GATE)

    def test_manual_full_fallback_uses_full_universe(self):
        selection = classify(
            ["src/salus_interfaces/msg/VehicleCommand.msg"],
            context="full",
        )
        self.assertEqual(set(selection.smokes), set(ids(participation="full")))

    def test_cli_full_json_and_stdout_use_effective_universe(self):
        stdout = io.StringIO()
        argv = [
            "ci_select_smokes.py",
            "--context",
            "full",
            "--full-reason",
            "workflow dispatch",
            "--json",
        ]
        with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(stdout):
            self.assertEqual(main(), 0)

        rendered = stdout.getvalue()
        payload = json.loads(rendered[rendered.index("{\n"):])
        effective = list(ids(participation="full"))
        matrix_ids = [entry["id"] for entry in json.loads(payload["smoke_matrix"])["include"]]
        selected_block = rendered.split(
            "[ci-selector] selected smokes:\n", 1
        )[1].split("[ci-selector] skipped smokes:\n", 1)[0]
        stdout_ids = [line[4:] for line in selected_block.splitlines() if line.startswith("  - ")]

        self.assertEqual(matrix_ids, effective)
        self.assertEqual(payload["selected_smokes"], effective)
        self.assertEqual(payload["skipped_smokes"], [])
        self.assertEqual(stdout_ids, effective)

    def test_cli_lists_follow_matrix_in_each_context(self):
        for context in ("pr", "main", "full"):
            with self.subTest(context=context):
                stdout = io.StringIO()
                argv = [
                    "ci_select_smokes.py",
                    "--context",
                    context,
                    "--full-reason",
                    "test",
                    "--json",
                ]
                with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(stdout):
                    self.assertEqual(main(), 0)
                payload = json.loads(stdout.getvalue()[stdout.getvalue().index("{\n"):])
                matrix_ids = [
                    entry["id"] for entry in json.loads(payload["smoke_matrix"])["include"]
                ]
                self.assertEqual(payload["selected_smokes"], matrix_ids)

    def test_targeted_selection_emits_only_selected_matrix_ids(self):
        selection = classify(["src/salus_web/salus_web/bridge.py"], context="main")
        matrix = json.loads(outputs(selection)["smoke_matrix"])
        self.assertTrue(outputs(selection)["run_smokes"] == "true")
        self.assertEqual(
            [entry["id"] for entry in matrix["include"]],
            ["integration"],
        )

    def test_fast_gate_only_emits_empty_matrix(self):
        selection = classify(["README.md"])
        matrix = json.loads(outputs(selection)["smoke_matrix"])
        self.assertEqual(outputs(selection)["run_smokes"], "false")
        self.assertEqual(matrix, {"include": []})


if __name__ == "__main__":
    unittest.main()
