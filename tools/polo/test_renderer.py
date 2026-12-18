import os
from pathlib import Path
import subprocess
import unittest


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
