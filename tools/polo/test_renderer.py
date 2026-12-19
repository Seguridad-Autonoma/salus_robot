import os
from pathlib import Path
import subprocess
import unittest
import tempfile


class Renderer(unittest.TestCase):
    def select(self, mode, available):
        return subprocess.run(
            ["bash", "-euc", '''
            source tools/polo/renderer.sh
            polo_probe_nvidia() {
                candidate=(--device=/dev/nvidia0)
                return "$1"
            }
            polo_select_renderer "$1"
            printf '%s\n' "${polo_render_args[@]}"
            ''', "test", str(int(not available))],
            cwd=Path(__file__).resolve().parents[2],
            env=dict(os.environ, SALUS_POLO_RENDERER=mode),
            text=True, capture_output=True)

    def test_power_gate_precedes_docker_and_checks_again_after_egl(self):
        # Stub only hardware discovery and Docker. Exercise the actual selector
        # and EGL command, including timeout, with a temporary runtime_status.
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            status = root / "runtime_status"
            calls = root / "calls"
            docker = root / "docker"
            docker.write_text(
                '#!/bin/bash\n'
                'echo "$*" >> "$CALLS"\n'
                'echo "$AFTER" > "$STATUS"\n')
            docker.chmod(0o700)
            for mode in ("auto", "nvidia", "cpu"):
                for state in ("missing", "empty", "unsupported", "suspended",
                              "suspending", "resuming", "error", "active", "race"):
                    with self.subTest(mode=mode, state=state):
                        status.unlink(missing_ok=True)
                        calls.unlink(missing_ok=True)
                        if state != "missing":
                            status.write_text("" if state == "empty" else
                                              ("active" if state == "race" else state) + "\n")
                        result = subprocess.run(
                            ["bash", "-euc", """
                            source tools/polo/renderer.sh
                            polo_nvidia_mounts() {
                                vendor=/fake
                                device_power=$STATUS
                                candidate=(--device=/dev/nvidia0)
                            }
                            polo_select_renderer image
                            echo "${polo_render_args[*]}"
                            """],
                            cwd=Path(__file__).resolve().parents[2],
                            env=dict(os.environ, PATH=str(root)+":"+os.environ["PATH"],
                                     SALUS_POLO_RENDERER=mode, STATUS=str(status),
                                     AFTER="suspended" if state == "race" else "active",
                                     CALLS=str(calls)), capture_output=True, text=True)
                        self.assertEqual(calls.exists(),
                                         mode != "cpu" and state in ("active", "race"))
                        if mode == "cpu" or state == "active":
                            self.assertEqual(result.returncode, 0, result.stderr)
                            selected = "cpu" if mode == "cpu" else "nvidia"
                            self.assertIn("SALUS_POLO_RENDERER=" + selected, result.stdout)
                        else:
                            self.assertEqual(result.returncode, 75, result.stderr)
                            self.assertEqual(result.stdout, "")

    def test_no_automatic_retry_after_gpu_timeout_or_suspend(self):
        for code in (75, 124, 137, 143):
            result = subprocess.run(
                ["bash", "-euc", 'source tools/polo/renderer.sh; '
                 'polo_probe_nvidia() { return "$1"; }; polo_select_renderer "$1"',
                 "test", str(code)], cwd=Path(__file__).resolve().parents[2],
                env=dict(os.environ, SALUS_POLO_RENDERER="auto"), capture_output=True)
            self.assertEqual(result.returncode, code)

    def test_prefers_working_nvidia(self):
        result = self.select("", True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("SALUS_POLO_RENDERER=nvidia", result.stdout)
        self.assertNotIn("LIBGL_ALWAYS_SOFTWARE", result.stdout)

    def test_cpu_does_not_inherit_gpu_mounts(self):
        for mode, available in [("auto", False), ("cpu", True)]:
            result = self.select(mode, available)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("LP_NUM_THREADS=2", result.stdout)
            self.assertIn("LIBGL_ALWAYS_SOFTWARE=1", result.stdout)
            self.assertNotIn("/dev/nvidia", result.stdout)

    def test_explicit_failure(self):
        for mode in ("nvidia", "typo"):
            self.assertNotEqual(self.select(mode, False).returncode, 0)

    def test_generic_launchers(self):
        for script in ("sim.sh", "sim_operational.sh"):
            for mode, headless in (("auto", True), ("auto", False), ("cpu", True)):
                result = subprocess.run(
                    ["bash", "-ec", '''
                    docker() {
                        case "$*" in
                            *"config --images"*) echo image ;;
                            *" -f - run "*) cat; echo "$*" ;;
                            *" exec "*) echo "$*" ;;
                        esac
                    }
                    xhost() { :; }
                    source() {
                        builtin source "$@"
                        polo_probe_nvidia() { candidate=(--device=/dev/nvidia0 -v /lib/a:/lib/a:ro); }
                    }
                    export -f docker xhost source
                    bash "tools/$1" --generic ${2}
                    ''', "test", script, "--headless" if headless else ""],
                    cwd=Path(__file__).resolve().parents[2],
                    env=dict(os.environ, SALUS_POLO_RENDERER=mode),
                    text=True, capture_output=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                if mode == "cpu":
                    self.assertIn("LP_NUM_THREADS=2", result.stdout)
                    self.assertNotIn("--headless-rendering", result.stdout)
                else:
                    self.assertIn("SALUS_POLO_RENDERER=nvidia", result.stdout)
                    self.assertIn("/dev/nvidia0", result.stdout)
                    if not headless:
                        self.assertIn("__GLX_VENDOR_LIBRARY_NAME=nvidia", result.stdout)
                    elif script == "sim.sh":
                        self.assertIn("--headless-rendering", result.stdout)
