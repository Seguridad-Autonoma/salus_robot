"""Exercise planning, failure propagation and the final Actions check."""
import json
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch

from tools.ci_select_smokes import classify, outputs
from tools.run_ci_group import run_group
from tools.run_registered_smoke import main as run_scenario
from tools.smoke_registry import ids, nightly_matrix


class JobsTest(unittest.TestCase):
    def test_protected_changes_always_require_humble(self):
        for paths, required in [
            (["README.md", "docs/ci-change-aware.md"], "false"),
            (["docs/package-map.yaml"], "true"),
            (["docs/runbooks/real-mvp.md"], "true"),
            (["docs/migration-evidence/intent/camera-ptz-real-runtime-20260907.md"], "true"),
            (["README.md", "src/salus_evaluation/example.py"], "true"),
            (["src/salus_web/salus_web/protocol.py", "src/salus_web/README.md"], "false"),
            (["src/salus_navigation/salus_navigation/route_geometry.py"], "false"),
            (["src/salus_navigation/salus_navigation/nav_command_server.py"], "true"),
            (["src/salus_navigation/salus_navigation/path_health.py"], "true"),
            (["src/salus_web/salus_web/protocol.py", "src/salus_control/test/x.py"], "true"),
            (["src/salus_navigation_bt/src/a.cpp"], "true"),
            (["src/salus_hardware/salus_hardware/driver.py"], "true"),
            (["tools/ci_essential.sh"], "true"),
            (["src/salus_web/package.xml"], "true"),
            (["docs/migration-status.yaml", "tools/experiments/example.py"], "false"),
            ([], "true"),
        ]:
            plan = outputs(classify(paths))
            self.assertEqual(plan["run_build"], required, paths)
            self.assertEqual(plan["run_smokes"], required, paths)
            self.assertEqual(plan["run_build_unit"], "false", paths)
        for context in ("main", "full"):
            plan = outputs(classify(["README.md"], context=context))
            self.assertEqual(plan["run_build"], "true")
            self.assertEqual(plan["run_build_unit"], "true")

    def test_workflow_uses_one_build_for_protected_pr(self):
        workflow = (Path(__file__).resolve().parents[1] / ".github/workflows/ci.yml").read_text()
        self.assertIn("run_build_unit: ${{ steps.scope.outputs.run_build_unit }}", workflow)
        self.assertIn("if: needs.classify-changes.outputs.run_build_unit == 'true'", workflow)
        self.assertIn("RUN_BUILD: ${{ needs.classify-changes.outputs.run_build_unit }}", workflow)
        self.assertIn("bash tools/ci_essential.sh", workflow)
        self.assertIn("bash tools/ci_ros.sh", workflow)
        plan = outputs(classify(["src/salus_interfaces/msg/VehicleCommand.msg"]))
        self.assertEqual(json.loads(plan["group_matrix"])["include"], [
            {"id": "essential-ros", "scenarios": "safety integration"}
        ])

    def test_every_selected_scenario_appears_exactly_once(self):
        for context in ("pr", "main", "full"):
            for path in ["Dockerfile", "README.md", "src/salus_web/a", "src/salus_navigation/a"]:
                plan = classify([path], context=context)
                groups = json.loads(outputs(plan)["group_matrix"])["include"]
                actual = [name for group in groups for name in group["scenarios"].split()]
                self.assertCountEqual(actual, plan.smokes)
                if context == "full":
                    self.assertEqual(len(groups), len(actual))
                elif context == "pr":
                    self.assertEqual(len(groups), int(bool(actual)))
                else:
                    self.assertEqual(len(groups), min(2, len(actual)))
        self.assertEqual(set(ids(participation="pr")), {"safety", "integration"})

    def test_ci_runner_accepts_every_main_scenario_after_pr_reduction(self):
        with patch("tools.run_registered_smoke.subprocess.call", return_value=0) as run:
            for name in ids(participation="main"):
                with patch("sys.argv", ["runner", name, "--context", "ci"]), patch("builtins.print"):
                    self.assertEqual(run_scenario(), 0)
            self.assertEqual(run.call_count, 6)
            with patch("sys.argv", ["runner", "web_cockpit", "--context", "ci"]), patch("sys.stderr"):
                with self.assertRaises(SystemExit):
                    run_scenario()
            self.assertEqual(run.call_count, 6)

    def test_group_keeps_running_after_failure(self):
        with patch("tools.run_ci_group.subprocess.run") as run:
            run.side_effect = [subprocess.CompletedProcess([], code) for code in (1, 0, 0)]
            with patch.dict("os.environ", {"GITHUB_STEP_SUMMARY": ""}), patch("builtins.print"):
                self.assertEqual(run_group(["control", "safety"], "ci"), 1)
                self.assertEqual(run_group(["integration"], "ci"), 0)
            self.assertEqual([c.args[0][2] for c in run.call_args_list],
                             ["control", "safety", "integration"])
        with self.assertRaises(ValueError):
            run_group([], "ci")

    def test_gate_rejects_omissions_and_failures(self):
        def gate(build="success", smoke="success", classify="success", rb="true", rs="true"):
            return subprocess.run(
                ["bash", str(Path(__file__).with_name("ci_gate.sh"))],
                env=dict(CLASSIFY_RESULT=classify, BUILD_RESULT=build, SMOKE_RESULT=smoke,
                         RUN_BUILD=rb, RUN_SMOKES=rs), capture_output=True
            ).returncode

        self.assertEqual(gate(), 0)
        self.assertEqual(gate("skipped", "skipped", rb="false", rs="false"), 0)
        self.assertEqual(gate(smoke="skipped", rs="false"), 0)
        for status in ("cancelled", "skipped", "failure", ""):
            self.assertNotEqual(gate(build=status), 0)
            self.assertNotEqual(gate(smoke=status), 0)
            self.assertNotEqual(gate(classify=status), 0)
        self.assertNotEqual(gate(rs=""), 0)

    def test_manual_nightly_filters_before_running(self):
        jobs = nightly_matrix(3, "routes")["include"]
        self.assertEqual([(j["id"], j["repetitions"]) for j in jobs], [("routes", 3)])
        for name in ("missing", "web_cockpit", ""):
            with self.assertRaises(ValueError):
                nightly_matrix(3, name)

    def test_nightly_keeps_diagnostics_and_intermittent_coverage(self):
        counts = {job["id"]: job["repetitions"] for job in nightly_matrix()["include"]}
        self.assertEqual(counts["patrol_battery"], 1)
        self.assertEqual(counts["vector_keepout_long_range"], 1)
        self.assertEqual(counts["routes"], 10)
        self.assertEqual(counts["snapshot"], 10)
