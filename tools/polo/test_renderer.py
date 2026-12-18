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
