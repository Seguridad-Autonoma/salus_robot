"""Control-flow tests for the persistent real-runtime cache."""

from __future__ import annotations

import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import tempfile
import unittest


SOURCE_ROOT = Path(__file__).resolve().parents[1]


class RealRuntimeCacheTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tempdir = tempfile.TemporaryDirectory(prefix="salus-real-cache-test-")
        self.root = Path(self.tempdir.name)
        self.repo = self.root / "repo"
        self.repo.mkdir()
        (self.repo / "tools").mkdir()
        (self.repo / "src").mkdir()
        for name in (
            "real_runtime_common.sh",
            "prepare_real_runtime.sh",
            "prepare_field_monitor.sh",
            "real_runtime_exec.sh",
            "build_real_image.sh",
        ):
            shutil.copy2(SOURCE_ROOT / "tools" / name, self.repo / "tools" / name)
        shutil.copy2(SOURCE_ROOT / "Dockerfile.real", self.repo / "Dockerfile.real")
        shutil.copy2(SOURCE_ROOT / "entrypoint.sh", self.repo / "entrypoint.sh")
        shutil.copy2(SOURCE_ROOT / "dependencies.repos", self.repo / "dependencies.repos")

        self._git("init", "-q")
        self._git("config", "user.email", "test@example.invalid")
        self._git("config", "user.name", "Runtime Cache Test")
        (self.repo / "marker.txt").write_text("base\n", encoding="utf-8")
        (self.repo / "src" / "marker.txt").write_text("source\n", encoding="utf-8")
        self.deleted_asset = self.repo / "src" / "salus_navigation" / "config" / "obsolete.xml"
        self.deleted_asset.parent.mkdir(parents=True)
        self.deleted_asset.write_text("<obsolete/>\n", encoding="utf-8")
        self.field_header = self.repo / "tools/experiments/outer_slowdown/field.hpp"
        self.field_header.parent.mkdir(parents=True)
        self.field_header.write_text("// initial")
        self._git("add", ".")
        self._git("commit", "-qm", "base")
        self.initial_sha = self._git_output("rev-parse", "HEAD")

        self.fake_bin = self.root / "bin"
        self.fake_bin.mkdir()
        self.cache = self.root / "cache"
        self.docker_log = self.root / "docker.log"
        self.docker_state = self.root / "docker.state"
        self.docker_state.write_text("sha256:base\n", encoding="utf-8")
        self._write_fake_docker()
        clock = self.fake_bin / "timedatectl"
        clock.write_text("#!/bin/sh\necho yes\n")
        clock.chmod(0o755)

        self.env = os.environ.copy()
        self.env.update(
            {
                "PATH": f"{self.fake_bin}:{self.env['PATH']}",
                "SALUS_REAL_CACHE_DIR": str(self.cache),
                "SALUS_ROBOT_STATE_DIR": str(self.root / "state"),
                "SALUS_FIELD_OUTER_RESTART": "false",
                "SALUS_REAL_IMAGE": "salus-robot:humble-real",
                "FAKE_DOCKER_LOG": str(self.docker_log),
                "FAKE_DOCKER_STATE": str(self.docker_state),
            }
        )

    def tearDown(self) -> None:
        self.tempdir.cleanup()

    def _git(self, *args: str) -> None:
        subprocess.run(
            ["git", *args], cwd=self.repo, check=True, stdout=subprocess.PIPE
        )

    def _git_output(self, *args: str) -> str:
        return subprocess.check_output(["git", *args], cwd=self.repo, text=True).strip()

    def _commit_marker(self, value: str) -> str:
        (self.repo / "marker.txt").write_text(f"{value}\n", encoding="utf-8")
        self._git("add", "marker.txt")
        self._git("commit", "-qm", value)
        return self._git_output("rev-parse", "HEAD")

    def _change_dependency_pins(self) -> tuple[str, str]:
        manifest_path = self.repo / "dependencies.repos"
        manifest = manifest_path.read_text(encoding="utf-8")
        old_pins = re.findall(r"^    version: ([0-9a-f]{40})$", manifest, re.MULTILINE)
        self.assertEqual(len(old_pins), 2)
        new_pins = ("1" * 40, "2" * 40)
        for old_pin, new_pin in zip(old_pins, new_pins):
            manifest = manifest.replace(old_pin, new_pin, 1)
        manifest_path.write_text(manifest, encoding="utf-8")
        self._git("add", "dependencies.repos")
        self._git("commit", "-qm", "dependency pin change")
        return old_pins[0], old_pins[1]

    def _run(self, script: str, *args: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [str(self.repo / "tools" / script), *args],
            cwd=self.repo,
            env=self.env,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )

    def _prepare_initial(self) -> subprocess.CompletedProcess[str]:
        return self._run("prepare_real_runtime.sh", "--adopt-validated-image")

    def _log(self) -> list[str]:
        if not self.docker_log.exists():
            return []
        return self.docker_log.read_text(encoding="utf-8").splitlines()

    def _write_fake_docker(self) -> None:
        fake = self.fake_bin / "docker"
        fake.write_text(
            r'''#!/usr/bin/env python3
import os
from pathlib import Path
import re
import sys

log = Path(os.environ["FAKE_DOCKER_LOG"])
state = Path(os.environ["FAKE_DOCKER_STATE"])
args = sys.argv[1:]

def record(value):
    with log.open("a", encoding="utf-8") as stream:
        stream.write(value + "\n")

def image_id():
    return state.read_text(encoding="utf-8").strip()

if args[:2] == ["image", "inspect"]:
    record("inspect")
    fmt = args[args.index("--format") + 1] if "--format" in args else ""
    if "Architecture" in fmt:
        print("amd64")
    elif "Created" in fmt:
        print("2026-01-01T00:00:00Z")
    else:
        print(image_id())
    raise SystemExit(0)

if args and args[0] == "build":
    next_id = sum(1 for line in log.read_text(encoding="utf-8").splitlines()
                  if line == "build") + 1 if log.exists() else 1
    state.write_text(f"sha256:built{next_id}\n", encoding="utf-8")
    record("build")
    raise SystemExit(0)

if args and args[0] == "run":
    network = args[args.index("--network") + 1] if "--network" in args else "default"
    record(f"run network={network}")
    mounts = {}
    index = 0
    while index < len(args):
        if args[index] in ("-v", "--volume"):
            host, destination, *_ = args[index + 1].split(":", 2)
            mounts[destination] = Path(host)
            index += 2
        else:
            index += 1

    if "/out" in mounts:
        import hashlib
        assert network == "none"
        assert "bash build_field.sh" in args[-1] and "bash check_field.sh" in args[-1]
        record("field-build")
        if os.environ.get("FAKE_FIELD_FAIL"):
            raise SystemExit(18)
        out = mounts["/out"]
        with (out / "binaries").open("w") as manifest:
            for name in ("collision_monitor", "libcollision_monitor_core.so"):
                data = name.encode()
                (out / name).write_bytes(data)
                manifest.write(f"{hashlib.sha256(data).hexdigest()}  {name}\n")
        (out / "collision_monitor").chmod(0o755)
    elif network == "host":
        record("host-args=" + " ".join(args))
    elif network == "bridge":
        output = mounts["/output"]
        manifest = mounts["/input/dependencies.repos"].read_text(encoding="utf-8")
        versions = re.findall(r"^    version: ([0-9a-f]{40})$", manifest, re.MULTILINE)
        record("bridge-versions=" + ",".join(versions))
        record("bridge-command=" + " ".join(args).replace("\n", " "))
        for package in ("rslidar_sdk", "rslidar_msg"):
            (output / "src" / package / ".git").mkdir(parents=True)
        (output / "src" / ".salus_complete").write_text("ok\n", encoding="utf-8")
        (output / ".salus_complete").write_text("ok\n", encoding="utf-8")
    elif network == "none":
        mounts["/ros2_ws/build"].mkdir(parents=True, exist_ok=True)
        mounts["/ros2_ws/install"].mkdir(parents=True, exist_ok=True)
        mounts["/ros2_ws/log"].mkdir(parents=True, exist_ok=True)
        (mounts["/ros2_ws/build"] / "fake-colcon.marker").write_text("built\n", encoding="utf-8")
    raise SystemExit(0)

record("unexpected " + " ".join(args))
raise SystemExit(2)
''',
            encoding="utf-8",
        )
        fake.chmod(fake.stat().st_mode | stat.S_IXUSR)

    def test_t1_identical_preparation_reuses_everything(self) -> None:
        first = self._prepare_initial()
        self.assertEqual(first.returncode, 0, first.stderr)
        before = len(self._log())
        second = self._run("prepare_real_runtime.sh")
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertIn("IMAGE_ACTION=reused", second.stdout)
        self.assertIn("DEPS_ACTION=reused", second.stdout)
        self.assertIn("WORKSPACE_ACTION=reused", second.stdout)
        self.assertEqual(
            [line for line in self._log() if line != "inspect"],
            [line for line in self._log()[:before] if line != "inspect"],
        )

    def test_t2_source_fast_forward_is_incremental_and_reuses_image(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        self._commit_marker("fast-forward")
        result = self._run("prepare_real_runtime.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("IMAGE_ACTION=reused", result.stdout)
        self.assertIn("DEPS_ACTION=reused", result.stdout)
        self.assertIn("WORKSPACE_ACTION=incremental_build", result.stdout)
        self.assertEqual(sum(line == "build" for line in self._log()), 0)
        self.assertEqual(sum("network=bridge" in line for line in self._log()), 1)
        self.assertEqual(sum("network=none" in line for line in self._log()), 2)

    def test_t2b_deleted_source_asset_prunes_only_its_package_build_state(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        workspace = self.cache / "workspace" / self._prepared_value("WORKSPACE_KEY")
        stale_build = workspace / "build" / "salus_navigation" / "config" / "obsolete.xml"
        stale_install = workspace / "install" / "salus_navigation" / "config" / "obsolete.xml"
        preserved = workspace / "log" / "persistent.marker"
        stale_build.parent.mkdir(parents=True)
        stale_install.parent.mkdir(parents=True)
        stale_build.write_text("stale\n", encoding="utf-8")
        stale_install.write_text("stale\n", encoding="utf-8")
        preserved.write_text("keep\n", encoding="utf-8")
        self.deleted_asset.unlink()
        self._git("add", "-u")
        self._git("commit", "-qm", "remove obsolete navigation asset")

        result = self._run("prepare_real_runtime.sh")

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("WORKSPACE_ACTION=incremental_build", result.stdout)
        self.assertIn("WORKSPACE_PRUNED_PACKAGES=salus_navigation", result.stdout)
        self.assertFalse(stale_build.exists())
        self.assertFalse(stale_install.exists())
        self.assertTrue(preserved.exists())

    def test_incremental_build_prunes_legacy_private_rtk_artifacts_once(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        workspace = self.cache / "workspace" / self._prepared_value("WORKSPACE_KEY")
        name = "rtk_sources.local.yaml"
        build = workspace / "build/salus_hardware/config" / name
        installed = workspace / "install/salus_hardware/share/salus_hardware/config" / name
        keep = workspace / "build/salus_navigation/marker"
        keep.parent.mkdir(parents=True, exist_ok=True)
        keep.touch()
        private = self.root / name
        private.write_text("fixture")
        for cached, target in ((build, "/ros2_ws/src/salus_hardware/config/" + name),
                               (installed, private)):
            with self.subTest(cached=cached):
                cached.parent.mkdir(parents=True, exist_ok=True)
                cached.symlink_to(target)
                self._commit_marker(str(cached.relative_to(workspace)))
                result = self._run("prepare_real_runtime.sh")
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("WORKSPACE_ACTION=incremental_build", result.stdout)
                self.assertIn("WORKSPACE_PRUNED_PACKAGES=salus_hardware", result.stdout)
                self.assertFalse(os.path.lexists(cached))
                self.assertEqual(private.read_text(), "fixture")
                self.assertTrue(keep.exists())

        self._commit_marker("next")
        result = self._run("prepare_real_runtime.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("WORKSPACE_PRUNED_PACKAGES", result.stdout)

    def test_t3_recipe_change_rebuilds_image_and_uses_new_workspace(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        old_workspace = self._prepared_value("WORKSPACE_KEY")
        with (self.repo / "Dockerfile.real").open("a", encoding="utf-8") as stream:
            stream.write("# recipe test change\n")
        self._git("add", "Dockerfile.real")
        self._git("commit", "-qm", "recipe change")
        result = self._run("prepare_real_runtime.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("IMAGE_ACTION=rebuilt", result.stdout)
        self.assertNotEqual(old_workspace, self._prepared_value("WORKSPACE_KEY"))
        self.assertEqual(sum(line == "build" for line in self._log()), 1)

    def test_t4_dependency_pin_change_imports_without_image_rebuild(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        old_workspace = self._prepared_value("WORKSPACE_KEY")
        old_sdk_pin, old_msg_pin = self._change_dependency_pins()
        result = self._run("prepare_real_runtime.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("IMAGE_ACTION=reused", result.stdout)
        self.assertIn("DEPS_ACTION=imported", result.stdout)
        self.assertNotEqual(old_workspace, self._prepared_value("WORKSPACE_KEY"))
        self.assertEqual(sum(line == "build" for line in self._log()), 0)
        self.assertEqual(sum("network=bridge" in line for line in self._log()), 2)
        self.assertIn(
            "bridge-versions=" + ("1" * 40) + "," + ("2" * 40), self._log()
        )
        bridge_command = next(
            line for line in self._log() if line.startswith("bridge-command=")
        )
        self.assertNotIn(old_sdk_pin, bridge_command)
        self.assertNotIn(old_msg_pin, bridge_command)

    def test_t5_incomplete_dependency_cache_is_replaced(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        deps_dir = self.cache / "dependencies" / self._prepared_value("DEPS_HASH")
        (deps_dir / "stale-cache-marker").write_text("invalid\n", encoding="utf-8")
        (deps_dir / ".salus_complete").unlink()
        before = sum("network=bridge" in line for line in self._log())

        result = self._run("prepare_real_runtime.sh")

        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("DEPS_ACTION=imported", result.stdout)
        self.assertEqual(
            sum("network=bridge" in line for line in self._log()), before + 1
        )
        self.assertTrue((deps_dir / ".salus_complete").exists())
        self.assertTrue((deps_dir / "src" / "rslidar_sdk").is_dir())
        self.assertTrue((deps_dir / "src" / "rslidar_msg").is_dir())
        self.assertFalse((deps_dir / "stale-cache-marker").exists())
        self.assertFalse(any(deps_dir.glob(".tmp.*")))

    def test_t6_divergent_head_gets_clean_workspace_without_image_rebuild(self) -> None:
        prepared_sha = self._commit_marker("prepared")
        self.assertEqual(self._run("prepare_real_runtime.sh", "--adopt-validated-image").returncode, 0)
        self._git("checkout", "-q", "--detach", self.initial_sha)
        self._commit_marker("divergent")
        result = self._run("prepare_real_runtime.sh")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("IMAGE_ACTION=reused", result.stdout)
        self.assertIn("DEPS_ACTION=reused", result.stdout)
        self.assertIn("WORKSPACE_ACTION=clean_build", result.stdout)
        self.assertEqual(sum(line == "build" for line in self._log()), 0)
        self.assertEqual(sum("network=none" in line for line in self._log()), 2)
        self.assertNotEqual(prepared_sha, self._git_output("rev-parse", "HEAD"))

    def test_t7_dirty_tree_fails_before_mutating_reusable_state(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        prepared = (self.cache / "prepared.env").read_text(encoding="utf-8")
        before = len(self._log())
        (self.repo / "untracked.txt").write_text("dirty\n", encoding="utf-8")
        result = self._run("prepare_real_runtime.sh")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("working tree is dirty", result.stderr)
        self.assertEqual(prepared, (self.cache / "prepared.env").read_text(encoding="utf-8"))
        self.assertEqual(before, len(self._log()))

    def test_t8_exec_rejects_stale_source_before_docker(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        self._commit_marker("stale")
        before = len(self._log())
        result = self._run("real_runtime_exec.sh", "--", "ros2", "pkg", "prefix", "salus_description")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("runtime preparation is stale (source)", result.stderr)
        self.assertEqual(
            [line for line in self._log() if not line.startswith("inspect")],
            [line for line in self._log()[:before] if not line.startswith("inspect")],
        )

    def test_t9_force_flags_have_separate_effects(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        workspace_before = self._prepared_value("WORKSPACE_KEY")
        result = self._run("prepare_real_runtime.sh", "--force-workspace-rebuild")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("IMAGE_ACTION=reused", result.stdout)
        self.assertIn("WORKSPACE_ACTION=clean_build", result.stdout)
        self.assertEqual(sum(line == "build" for line in self._log()), 0)
        self.assertEqual(workspace_before, self._prepared_value("WORKSPACE_KEY"))

        result = self._run("prepare_real_runtime.sh", "--force-image-rebuild")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("IMAGE_ACTION=rebuilt", result.stdout)
        self.assertEqual(sum(line == "build" for line in self._log()), 1)
        self.assertNotEqual(workspace_before, self._prepared_value("WORKSPACE_KEY"))

    def test_t10_exec_uses_prepared_image_id_and_host_network(self) -> None:
        self.assertEqual(self._prepare_initial().returncode, 0)
        result = self._run("real_runtime_exec.sh", "--", "ros2", "pkg", "prefix", "salus_description")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(any("network=host" in line for line in self._log()))

    def _prepare_field(self) -> Path:
        del self.env["SALUS_FIELD_OUTER_RESTART"]
        root = self.cache / "field-monitors"
        # Exercise the cold archive path against a local commit, without network.
        (self.repo / "nav2_collision_monitor").mkdir()
        (self.repo / "nav2_collision_monitor/node.cpp").write_text("// fixture")
        (self.repo / "LICENSE").write_text("fixture")
        self._git("add", "nav2_collision_monitor", "LICENSE")
        self._git("commit", "-qm", "fake navigation2")
        pin = self._git_output("rev-parse", "HEAD")
        helper = self.repo / "tools/prepare_field_monitor.sh"
        helper.write_text(helper.read_text().replace(
            "https://github.com/ros-navigation/navigation2.git", self.repo.as_uri()
        ).replace("a097086719c88f781aa59788eca29ac6ca5e56db", pin))
        self._git("commit", "-qam", "use local fixture")
        result = self._prepare_initial()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("FIELD_ACTION=built", result.stdout)
        expected = subprocess.check_output(
            ["git", "-c", "tar.umask=0002", "archive", "--format=tar", pin,
             "nav2_collision_monitor", "LICENSE"], cwd=self.repo,
        )
        self.assertEqual((root / f"{pin}.tar").read_bytes(), expected)
        return root / self._prepared_value("FIELD_MONITOR_KEY")

    def _runtime(self) -> subprocess.CompletedProcess[str]:
        return self._run("real_runtime_exec.sh", "--container-name", "salus-robot-real-runtime", "--", "true")

    def test_field_only_mounts_for_opted_in_robot_not_prestart(self) -> None:
        out = self._prepare_field()
        self.assertEqual(self._runtime().returncode, 0)
        self.assertNotIn("field-monitors", self._log()[-1])
        self.env["SALUS_FIELD_OUTER_RESTART"] = "true"
        probe = self._run("real_runtime_exec.sh", "--", "true")
        self.assertEqual(probe.returncode, 0, probe.stderr)
        self.assertNotIn("field-monitors", self._log()[-1])
        runtime = self._runtime()
        self.assertEqual(runtime.returncode, 0, runtime.stderr)
        for binary in ("collision_monitor", "libcollision_monitor_core.so"):
            self.assertIn(f"src={out}/{binary},dst=/opt/ros/humble/lib/", self._log()[-1])
            self.assertIn(f"/{binary},readonly", self._log()[-1])
        self.env["SALUS_FIELD_OUTER_RESTART"] = "false"
        self.assertEqual(self._runtime().returncode, 0)
        self.assertNotIn("field-monitors", self._log()[-1])

    def test_field_reuses_repairs_and_invalidates_by_inputs(self) -> None:
        out = self._prepare_field()
        self._commit_marker("unrelated")
        self.assertIn("FIELD_ACTION=reused", self._run("prepare_real_runtime.sh").stdout)
        self.env["SALUS_FIELD_OUTER_RESTART"] = "true"
        (out / "collision_monitor").write_bytes(b"changed")
        self.assertIn("field-binaries", self._runtime().stderr)
        self.assertNotIn("run network=host", self._log())
        self.assertIn("FIELD_ACTION=built", self._run("prepare_real_runtime.sh").stdout)
        self.assertEqual(self._runtime().returncode, 0)
        self.field_header.write_text("// changed")
        self._git("commit", "-qam", "change monitor")
        prepared = self.cache / "prepared.env"
        before = prepared.read_bytes()
        self.env["FAKE_FIELD_FAIL"] = "1"
        self.assertNotEqual(self._run("prepare_real_runtime.sh").returncode, 0)
        self.assertEqual(before, prepared.read_bytes())
        del self.env["FAKE_FIELD_FAIL"]
        self.assertIn("FIELD_ACTION=built", self._run("prepare_real_runtime.sh").stdout)
        self.assertNotEqual(self._prepared_value("FIELD_MONITOR_KEY"), out.name)
        self.assertTrue(out.is_dir())

    def test_field_refuses_missing_build_or_invalid_option(self) -> None:
        self.assertIn("FIELD_ACTION=disabled", self._prepare_initial().stdout)
        self.env["SALUS_FIELD_OUTER_RESTART"] = "true"
        self.assertIn("field-key", self._runtime().stderr)
        self.env["SALUS_FIELD_OUTER_RESTART"] = "typo"
        self.assertIn("field-option", self._runtime().stderr)
        self.assertEqual(self._run("prepare_real_runtime.sh").returncode, 2)
        self.assertNotIn("run network=host", self._log())

    def _prepared_value(self, name: str) -> str:
        values = {}
        for line in (self.cache / "prepared.env").read_text(encoding="utf-8").splitlines():
            key, value = line.split("=", 1)
            values[key] = value
        return values[name]


if __name__ == "__main__":
    unittest.main()
