#!/usr/bin/env python3
import unittest
from pathlib import Path

from tools.ci_select_smokes import ALL_SMOKES, PACKAGE_SMOKES
from tools.smoke_registry import BY_ID, SCENARIOS, ids, nightly_matrix, nightly_scripts

ROOT = Path(__file__).resolve().parents[1]
FAST_GATE = {
    "control",
    "localization_canonical",
    "sensor_selection",
    "safety",
    "integration",
    "navigation_canonical",
}


class SmokeRegistryTest(unittest.TestCase):
    def test_registered_scripts_exist(self):
        for scenario in SCENARIOS:
            with self.subTest(scenario=scenario["id"]):
                self.assertTrue((ROOT / scenario["script"]).is_file())

    def test_selector_only_references_registered_ids(self):
        registered = set(BY_ID)
        self.assertEqual(set(ALL_SMOKES), set(ids(participation="pr")))
        self.assertEqual(set(ids(participation="pr")), {"safety", "integration"})
        self.assertEqual(set(ids(participation="main")), FAST_GATE)
        for prefix, selected in PACKAGE_SMOKES.items():
            with self.subTest(prefix=prefix):
                self.assertLessEqual(set(selected), registered)

    def test_pr_workflow_is_registry_matrix_driven(self):
        workflow = (ROOT / ".github/workflows/ci.yml").read_text(encoding="utf-8")
        self.assertIn("fromJSON(needs.classify-changes.outputs.group_matrix)", workflow)
        self.assertIn("--context pr", workflow)
        self.assertIn("--context main", workflow)
        self.assertIn("--context full", workflow)
        self.assertIn(
            'run_ci_group.py --context "$SMOKE_RUN_CONTEXT" "${scenarios[@]}"',
            workflow,
        )
        self.assertNotIn("run_smoke.sh ./tools/smoke_", workflow)

    def test_registered_runner_owns_execution_metadata(self):
        runner = (ROOT / "tools/run_registered_smoke.py").read_text(encoding="utf-8")
        self.assertIn('choices=("ci", "nightly", "manual")', runner)
        self.assertIn('timeout_context = "nightly" if args.context == "nightly" else "ci"', runner)
        self.assertIn('scenario["timeouts_s"][timeout_context]', runner)
        self.assertIn('scenario.get("env", {})', runner)
        self.assertIn('scenario["script"]', runner)

    def test_nightly_workflow_is_registry_driven(self):
        workflow = (ROOT / ".github/workflows/nightly-smokes.yml").read_text(encoding="utf-8")
        runner = (ROOT / "tools/smoke_reliability.sh").read_text(encoding="utf-8")
        self.assertIn("args=(--nightly-matrix)", workflow)
        self.assertIn("max-parallel: 3", workflow)
        self.assertIn('python3 tools/smoke_registry.py "${args[@]}"', workflow)
        self.assertIn("SMOKE_SCENARIO_ID", runner)
        self.assertNotIn("scenarios=(", runner)
        self.assertGreater(len(nightly_scripts()), 0)

    def test_registry_records_current_known_nightly_drift_explicitly(self):
        self.assertFalse(BY_ID["navigation_canonical"]["participation"]["nightly"])
        self.assertFalse(BY_ID["navigation_no_obstacles"]["participation"]["nightly"])
        self.assertFalse(BY_ID["sensor_selection"]["participation"]["nightly"])
        self.assertFalse(BY_ID["web_cockpit"]["participation"]["pr"])
        self.assertFalse(BY_ID["web_cockpit"]["participation"]["full"])
        self.assertFalse(BY_ID["web_cockpit"]["participation"]["main"])
        self.assertFalse(BY_ID["web_cockpit"]["participation"]["nightly"])
        self.assertIn("stress", BY_ID["web_cockpit"]["tags"])
        self.assertTrue(BY_ID["sim_operational"]["participation"]["nightly"])
        self.assertTrue(BY_ID["operational_persistence"]["participation"]["nightly"])

    def test_nightly_override_updates_repetitions_and_job_budget(self):
        default = nightly_matrix()
        overridden = nightly_matrix(12)
        self.assertGreater(len(default["include"]), 0)
        by_id = {entry["id"]: entry for entry in overridden["include"]}
        for scenario_id, entry in by_id.items():
            self.assertEqual(entry["repetitions"], 12)
            timeout_s = BY_ID[scenario_id]["timeouts_s"]["nightly"]
            self.assertEqual(
                entry["job_timeout_minutes"],
                max(20, (12 * timeout_s + 900) // 60 + 1),
            )

    def test_nightly_override_rejects_non_positive_repetitions(self):
        with self.assertRaises(ValueError):
            nightly_matrix(0)

    def test_heavy_operational_nightly_budgets_cover_observed_healthy_envelope(self):
        self.assertEqual(BY_ID["sim_operational"]["timeouts_s"]["nightly"], 180)
        self.assertEqual(BY_ID["operational_persistence"]["timeouts_s"]["nightly"], 180)

    def test_navigation_nightly_budgets_cover_probe_and_cleanup_envelopes(self):
        # Evidence from available local smoke reports: failed route cleanup reached
        # 20 s and failed patrol cleanup reached 21 s. The remaining 20 s is an
        # explicit allowance for compose/runner staging outside report.json.
        requirements = {
            "routes": {"probe_s": 210, "cleanup_s": 20, "runner_s": 20},
            "patrol_battery": {"probe_s": 220, "cleanup_s": 21, "runner_s": 20},
        }
        for scenario_id, envelope in requirements.items():
            with self.subTest(scenario=scenario_id):
                timeout_s = BY_ID[scenario_id]["timeouts_s"]["nightly"]
                minimum = (
                    envelope["probe_s"]
                    + envelope["cleanup_s"]
                    + envelope["runner_s"]
                )
                self.assertGreaterEqual(timeout_s, minimum)

        self.assertEqual(BY_ID["routes"]["timeouts_s"]["nightly"], 250)
        self.assertEqual(BY_ID["patrol_battery"]["timeouts_s"]["nightly"], 270)


if __name__ == "__main__":
    unittest.main()
