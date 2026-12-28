#!/usr/bin/env python3
"""Static contract tests for the real MVP deployment assets."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).parents[1]
UNIT = ROOT / "deploy/systemd/salus-robot-real.service"
ENV = ROOT / "deploy/systemd/salus-robot-real.env.example"
START = ROOT / "tools/start_real_runtime.sh"
READY = ROOT / "tools/check_real_mvp_readiness.sh"
READY_PROBE = ROOT / "tools/real_mvp_readiness_probe.py"
RUNBOOK = ROOT / "docs/runbooks/real-mvp.md"


class DeploymentContractTests(unittest.TestCase):
    def test_unit_has_fail_closed_order_and_explicit_devices(self) -> None:
        text = UNIT.read_text(encoding="utf-8")
        self.assertIn("ExecStartPre=/opt/salus_robot/tools/check_real_mvp_authority.py", text)
        self.assertIn("ExecStart=/opt/salus_robot/tools/start_real_runtime.sh", text)
        self.assertIn("ExecStartPost=/opt/salus_robot/tools/check_real_mvp_readiness.sh", text)
        self.assertIn(
            "ExecStopPost=-/usr/bin/docker rm -f salus-robot-real-runtime", text
        )
        self.assertIn("User=admin", text)
        self.assertIn("Environment=HOME=/home/admin", text)
        self.assertNotIn("ConditionPathExists", text)
        self.assertNotIn("User=salus", text)
        self.assertNotIn("Group=salus", text)
        self.assertIn("SupplementaryGroups=dialout docker", text)
        self.assertIn("KillMode=control-group", text)
        self.assertIn("KillSignal=SIGINT", text)
        self.assertNotIn("--privileged", text)
        self.assertNotIn("salus-real-global-v2-wifi.service", text)

    def test_start_wrapper_reuses_runtime_and_maps_private_config(self) -> None:
        text = START.read_text(encoding="utf-8")
        self.assertIn("real_runtime_exec.sh", text)
        self.assertIn("--device /dev/ttyACM0", text)
        self.assertIn("--device /dev/ttyUSB0", text)
        self.assertIn("ros2 launch salus_bringup real_mvp.launch.py", text)
        self.assertIn("ntrip_config_path:=${ntrip_config_container}", text)
        self.assertIn("real_rolling_horizon:=${SALUS_REAL_ROLLING_HORIZON}", text)
        self.assertIn("serial_port:=${SALUS_SERIAL_PORT}", text)
        self.assertIn("patrol_runtime_dir:=${SALUS_PATROL_RUNTIME_DIR}", text)
        self.assertIn(
            'SALUS_PATROL_RUNTIME_DIR="${SALUS_PATROL_RUNTIME_DIR:-/ros2_ws/log/runtime/patrol}"',
            text,
        )
        self.assertIn("--container-name salus-robot-real-runtime", text)
        self.assertIn("SALUS_CAMERA_PASS_FILE", text)
        self.assertIn("camera_presets_file:=${SALUS_CAMERA_PRESETS_FILE}", text)
        self.assertNotIn("password", text.lower())
        self.assertNotIn("--privileged", text)

    def test_rolling_and_hybrid_selection_with_fake_runtime(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            start = root / "tools" / START.name
            start.parent.mkdir()
            start.write_bytes(START.read_bytes())
            runtime = start.with_name("real_runtime_exec.sh")
            runtime.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
            runtime.chmod(0o755)
            config = root / "src" / "fixture.yaml"
            config.parent.mkdir()
            config.touch()
            for rolling, hybrid, expected in (
                (None, None, "true"), ("true", None, "true"),
                ("false", None, "false"), ("false", "false", "false"),
                ("true", "true", "true"), (None, "true", "true"),
                (None, "false", "false"), ("true", "false", "false"),
                ("false", "true", None), ("invalid", None, None), (None, "invalid", None),
            ):
                with self.subTest(rolling=rolling, hybrid=hybrid):
                    env = {"PATH": os.defpath, "SALUS_BATTERY_SERIAL_PORT": "fixture",
                           "SALUS_NTRIP_CONFIG_PATH": str(config)}
                    if rolling is not None:
                        env["SALUS_REAL_ROLLING_HORIZON"] = rolling
                    if hybrid is not None:
                        env["SALUS_REAL_HYBRID_DISPATCH"] = hybrid
                    result = subprocess.run(["bash", str(start)], env=env,
                                            capture_output=True, text=True)
                    if expected is None:
                        self.assertEqual(result.returncode, 2)
                        self.assertEqual(result.stdout, "")
                    else:
                        self.assertEqual(result.returncode, 0, result.stderr)
                        args = result.stdout.splitlines()
                        self.assertIn(f"real_rolling_horizon:={rolling or 'true'}", args)
                        self.assertIn(f"real_hybrid_dispatch:={expected}", args)
                        self.assertIn(f"experimental_path_brake:={rolling or 'true'}", args)
            for rolling, brake, status in [
                ("true", "true", 0), ("true", "false", 0), ("false", "true", 2), ("true", "invalid", 2),
            ]:
                env = {"PATH": os.defpath, "SALUS_BATTERY_SERIAL_PORT": "fixture",
                       "SALUS_NTRIP_CONFIG_PATH": str(config),
                       "SALUS_REAL_ROLLING_HORIZON": rolling,
                       "SALUS_EXPERIMENTAL_PATH_BRAKE": brake}
                result = subprocess.run(["bash", str(start)], env=env,
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, status, result.stderr)
                if status:
                    self.assertEqual(result.stdout, "")
                else:
                    self.assertIn(f"experimental_path_brake:={brake}", result.stdout.splitlines())

    def test_real_runtime_waits_for_clock_sync_before_launch(self) -> None:
        runtime = ROOT / "tools/real_runtime_exec.sh"
        with tempfile.TemporaryDirectory() as tmp:
            timedatectl = Path(tmp) / "timedatectl"
            timedatectl.write_text('#!/bin/sh\nprintf "%s\\n" "$TEST_CLOCK_SYNC"\n')
            timedatectl.chmod(0o755)
            env = {
                "PATH": f"{tmp}:{os.defpath}",
                "SALUS_REAL_CACHE_DIR": f"{tmp}/missing-cache",
            }
            git = Path(tmp) / "git"
            git.write_text('#!/bin/sh\nprintf " M tools/real_runtime_exec.sh\\n"\n')
            git.chmod(0o755)
            for sync_state, expected in (
                ("no", "requires a synchronized host clock"),
                ("", "requires a synchronized host clock"),
                ("yes", "working tree is dirty"),
            ):
                with self.subTest(sync_state=sync_state):
                    result = subprocess.run(
                        ["bash", str(runtime), "--container-name",
                         "salus-robot-real-runtime", "--", "true"],
                        env={**env, "TEST_CLOCK_SYNC": sync_state},
                        capture_output=True, text=True, check=False,
                    )
                    self.assertEqual(result.returncode, 1)
                    self.assertIn(expected, result.stderr)

    def test_runtime_container_identity_is_only_for_the_main_launch(self) -> None:
        runtime = (ROOT / "tools/real_runtime_exec.sh").read_text(encoding="utf-8")
        authority = (ROOT / "tools/check_real_mvp_authority.py").read_text(
            encoding="utf-8"
        )
        readiness = READY.read_text(encoding="utf-8")

        self.assertIn("--container-name", runtime)
        self.assertIn("docker_args+=(--name", runtime)
        self.assertIn(
            "--container-name salus-robot-real-runtime",
            START.read_text(encoding="utf-8"),
        )
        self.assertNotIn("salus-robot-real-runtime", authority)
        self.assertNotIn("salus-robot-real-runtime", readiness)

    def test_runtime_shutdown_contract_keeps_sigint_and_legacy_untouched(self) -> None:
        unit = UNIT.read_text(encoding="utf-8")
        runtime = (ROOT / "tools/real_runtime_exec.sh").read_text(encoding="utf-8")
        self.assertIn("KillSignal=SIGINT", unit)
        self.assertIn(
            "ExecStopPost=-/usr/bin/docker rm -f salus-robot-real-runtime", unit
        )
        self.assertNotIn("salus-real-global-v2-wifi.service", unit)
        self.assertNotIn("systemctl stop", runtime)

    def test_readiness_is_minimal_and_causal(self) -> None:
        text = READY.read_text(encoding="utf-8")
        probe = READY_PROBE.read_text(encoding="utf-8")
        self.assertIn("real_runtime_exec.sh", text)
        self.assertIn("real_mvp_readiness_probe.py", text)
        self.assertIn("/navigation_startup/diagnostics", probe)
        self.assertIn("ACTIVE: ALL_NAV2_NODES_ACTIVE", probe)
        self.assertNotIn("sleep ", text)

    def test_external_config_and_runbook_are_explicit(self) -> None:
        env = ENV.read_text(encoding="utf-8")
        runbook = RUNBOOK.read_text(encoding="utf-8")
        self.assertIn("src/salus_hardware/config/rtk_sources.local.yaml", env)
        self.assertIn("SALUS_REAL_ROLLING_HORIZON=true", env.splitlines())
        self.assertIn("SALUS_REAL_HYBRID_DISPATCH=true", env.splitlines())
        self.assertIn("SALUS_FIELD_OUTER_RESTART=true", env)
        self.assertIn("SALUS_FIELD_OUTER_RESTART", runbook)
        self.assertIn("SALUS_PATROL_RUNTIME_DIR=/ros2_ws/log/runtime/patrol", env)
        self.assertIn("CAMERA_HOST=192.168.1.64", env)
        self.assertIn("CAMERA_USER=admin", env)
        self.assertIn("SALUS_CAMERA_PASS_FILE=/etc/salus/camera.pass", env)
        self.assertIn("SALUS_CAMERA_PRESETS_FILE=/ros2_ws/log/runtime/camera/presets.json", env)
        for item in (
            "prepare_real_runtime.sh",
            "real_runtime_exec.sh",
            "salus-real-global-v2-wifi.service",
            "/dev/ttyACM0",
            "/dev/ttyUSB0",
            "0600",
            "rollback",
            "admin",
            "HOME",
            "/ros2_ws/log/runtime/patrol",
        ):
            self.assertIn(item, runbook)
        self.assertNotIn("password", env.lower())

    def test_authority_checker_help_is_available_without_systemd(self) -> None:
        result = subprocess.run(
            ["python3", str(ROOT / "tools/check_real_mvp_authority.py"), "--help"],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
