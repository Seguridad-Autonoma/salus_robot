"""Focused contract tests for the real-runtime DDS environment."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import unittest


SOURCE_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_PATH = SOURCE_ROOT / "tools" / "real_runtime_exec.sh"


class RealRuntimeExecEnvironmentTest(unittest.TestCase):
    def setUp(self) -> None:
        self.source = SCRIPT_PATH.read_text(encoding="utf-8")

    def _evaluate_assignment(self, variable: str, env: dict[str, str]) -> str:
        prefix = f"{variable}="
        assignment = next(
            line for line in self.source.splitlines() if line.startswith(prefix)
        )
        result = subprocess.run(
            ["bash", "-c", f"set -u\n{assignment}\nprintf '%s' \"${{{variable}}}\""],
            env=env,
            check=True,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        return result.stdout

    def test_real_runtime_dds_defaults_and_docker_propagation(self) -> None:
        env = os.environ.copy()
        env.pop("RMW_IMPLEMENTATION", None)
        env.pop("ROS_DOMAIN_ID", None)

        self.assertEqual(
            self._evaluate_assignment("runtime_rmw_implementation", env),
            "rmw_cyclonedds_cpp",
        )
        self.assertEqual(self._evaluate_assignment("runtime_ros_domain_id", env), "0")
        self.assertIn(
            '-e "RMW_IMPLEMENTATION=${runtime_rmw_implementation}"', self.source
        )
        self.assertIn('-e "ROS_DOMAIN_ID=${runtime_ros_domain_id}"', self.source)
        self.assertIn('-e "ROS_LOCALHOST_ONLY=0"', self.source)

    def test_friction_trial_requires_explicit_opt_in(self) -> None:
        key = "SALUS_ALLOW_STEERING_FRICTION_TRIAL"
        self.assertIn('-e "' + key + '=${' + key + ':-false}"', self.source)
        launch = (SOURCE_ROOT / "src/salus_bringup/launch/real_mvp.launch.py").read_text()
        self.assertIn('"' + key + '", default_value="false"', launch)
        self.assertIn('"allow_steering_friction_trial": LaunchConfiguration(', launch)

    def test_camera_configuration_is_forwarded_without_password_environment(self) -> None:
        self.assertIn(
            "for camera_variable in CAMERA_HOST CAMERA_USER CAMERA_PORT CAMERA_CHANNEL",
            self.source,
        )
        self.assertIn('camera_value="${!camera_variable-}"', self.source)
        self.assertIn("--camera-pass-file", self.source)
        self.assertIn("CAMERA_PASS_FILE=/run/secrets/salus-camera-pass", self.source)
        self.assertIn("type=bind", self.source)
        self.assertIn("readonly", self.source)
        self.assertNotIn('CAMERA_PASS=${', self.source)

    def test_state_mount_is_independent_of_workspace_cache(self) -> None:
        env = os.environ.copy()
        env.pop("SALUS_ROBOT_STATE_DIR", None)
        env["XDG_DATA_HOME"] = "/tmp/test-salus-data"
        self.assertEqual(self._evaluate_assignment("runtime_state_dir", env), "/tmp/test-salus-data/salus_robot")
        env["SALUS_ROBOT_STATE_DIR"] = "/srv/robot-state"
        self.assertEqual(self._evaluate_assignment("runtime_state_dir", env), "/srv/robot-state")
        self.assertIn('-v "${runtime_state_dir}:/ros2_ws/state"', self.source)

    def test_early_occupied_bypass_is_forwarded_off_by_default(self) -> None:
        self.assertIn(
            '-e "SALUS_EARLY_OCCUPIED_BYPASS=${SALUS_EARLY_OCCUPIED_BYPASS:-false}"',
            self.source,
        )

    def test_operator_ros_domain_id_is_preserved(self) -> None:
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = "42"
        self.assertEqual(self._evaluate_assignment("runtime_ros_domain_id", env), "42")


if __name__ == "__main__":
    unittest.main()
