#!/usr/bin/env python3
"""Conservative change-aware selector for SALUS pull-request smoke tests."""

from __future__ import annotations

import argparse
import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

try:
    from tools.smoke_registry import ids as registry_ids
except ModuleNotFoundError:  # Direct execution: python3 tools/ci_select_smokes.py
    from smoke_registry import ids as registry_ids

PARTICIPATION_CONTEXTS = ("pr", "full", "main")
ALL_SMOKES = registry_ids(participation="pr")

FULL_PREFIXES = (
    ".github/workflows/",
    "tools/",
    "src/salus_interfaces/",
    "src/salus_bringup/",
    "src/salus_description/",
    "src/salus_simulation/",
    "src/salus_hardware/",
)
FULL_FILES = {
    "Dockerfile",
    "Dockerfile.real",
    "compose.yaml",
    "dependencies.repos",
    "entrypoint.sh",
    "docs/package-map.yaml",
}
FAST_ONLY_PREFIXES = ("docs/",)
FAST_ONLY_FILES = {
    ".editorconfig",
    ".gitignore",
    "AGENTS.md",
    "LICENSE",
    "README.md",
}

PACKAGE_SMOKES = {
    "src/salus_control/": {
        "control",
        "motion",
        "safety",
        "integration",
    },
    "src/salus_localization/": {
        "localization",
        "localization_canonical",
        "sensor_selection",
        "integration",
        "navigation",
        "navigation_canonical",
    },
    "src/salus_navigation/": {
        "safety",
        "integration",
        "navigation",
        "navigation_canonical",
        "navigation_no_obstacles",
        "zones",
        "routes",
        "patrol_battery",
        "snapshot",
    },
    "src/salus_navigation_dispatch/": {"safety", "navigation", "routes"},
    "src/salus_navigation_bt/": {
        "integration",
        "navigation",
        "navigation_canonical",
        "navigation_no_obstacles",
        "zones",
        "routes",
        "patrol_battery",
        "snapshot",
    },
    "src/salus_perception/": {
        "lidar",
        "integration",
        "navigation",
        "navigation_canonical",
    },
    "src/salus_web/": {
        "integration",
    },
    # No current runtime smoke owns salus_evaluation. Its unit/lint/build coverage
    # remains in the mandatory fast gate.
    "src/salus_evaluation/": set(),
}


@dataclass(frozen=True)
class Selection:
    classification: str
    full_ci: bool
    smokes: frozenset[str]
    changed_files: tuple[str, ...]
    reasons: tuple[str, ...]
    context: str

    @property
    def universe(self) -> tuple[str, ...]:
        return registry_ids(participation=self.context)

    @property
    def run_simulation_core(self) -> bool:
        return bool(
            self.smokes.intersection(
                registry_ids(family="core", participation=self.context)
            )
        )

    @property
    def run_navigation_missions(self) -> bool:
        return bool(
            self.smokes.intersection(
                registry_ids(family="navigation", participation=self.context)
            )
        )


def _smoke_lists(selection: Selection) -> tuple[list[str], list[str]]:
    """Return selected/skipped smoke ids in the effective context order."""
    selected = [name for name in selection.universe if name in selection.smokes]
    skipped = [name for name in selection.universe if name not in selection.smokes]
    return selected, skipped


def _clean_paths(paths: Iterable[str]) -> tuple[str, ...]:
    cleaned = []
    for raw in paths:
        path = raw.strip().replace("\\", "/")
        while path.startswith("./"):
            path = path[2:]
        if path:
            cleaned.append(path)
    return tuple(sorted(set(cleaned)))


def essential_path(path: str) -> bool:
    """Only known non-structural changes can bypass the Humble build."""
    file = Path(path)
    if path in FAST_ONLY_FILES or (file.parent == Path("docs") and file.suffix == ".md"):
        return True
    if path == "docs/migration-status.yaml" or (
        path.startswith("docs/migration-evidence/") and file.suffix == ".md"
    ):
        # This contract is read by a bringup test.
        return not path.endswith("/camera-ptz-real-runtime-20260907.md")
    if path.startswith("src/salus_") and file.name == "README.md":
        return True
    if path.startswith("docs/migration-evidence/") and file.suffix in {".png", ".jpg"}:
        return True
    if path in {"tools/benchmark_web_bridge.py", "tools/probe_waypoint_bypass.py"}:
        return True
    if file.suffix != ".py":
        return False
    if path.startswith(("tools/experiments/", "tools/obstacles/", "tools/polo/")):
        return True
    if path.startswith((
        "src/salus_web/salus_web/", "src/salus_incident/salus_incident/",
        "src/salus_evaluation/salus_evaluation/",
    )):
        return True
    if file.parent == Path("src/salus_navigation/salus_navigation"):
        return file.stem in {
            "navigation_profiles", "patrol_domain", "patrol_store", "plan_regression",
            "planner_failure", "route_geometry", "route_model", "route_progress",
            "nav_snapshot_server", "route_executor_node", "route_chunker",
            "route_anchor", "route_preparation", "snapshot_renderer",
        }
    return path.startswith((
        "src/salus_web/test/", "src/salus_incident/test/",
        "src/salus_evaluation/test/", "src/salus_navigation/test/",
    )) and file.name.startswith("test_")


def classify(
    paths: Iterable[str],
    *,
    context: str = "pr",
    force_full_reason: str | None = None,
) -> Selection:
    if context not in PARTICIPATION_CONTEXTS:
        raise ValueError(f"unsupported CI participation context: {context!r}")

    changed = _clean_paths(paths)
    universe = frozenset(registry_ids(participation=context))

    if force_full_reason:
        return Selection(
            classification="FULL",
            full_ci=True,
            smokes=universe,
            changed_files=changed,
            reasons=(force_full_reason,),
            context=context,
        )

    if not changed:
        return Selection(
            classification="FULL",
            full_ci=True,
            smokes=universe,
            changed_files=changed,
            reasons=("no changed files were available; conservative FULL CI fallback",),
            context=context,
        )

    if context == "pr":
        protected = [path for path in changed if not essential_path(path)]
        if not protected:
            return Selection("ESSENTIAL", False, frozenset(), changed,
                             ("Standalone PR checks selected for these paths",), context)
        return Selection(
            "FULL", True, universe, changed,
            tuple(f"{path}: protected or unclassified path requires Humble" for path in protected),
            context,
        )

    selected: set[str] = set()
    reasons: list[str] = []
    unknown: list[str] = []

    for path in changed:
        if path in FULL_FILES or any(path.startswith(prefix) for prefix in FULL_PREFIXES):
            reasons.append(f"{path}: shared/structural boundary requires FULL CI")
            return Selection(
                classification="FULL",
                full_ci=True,
                smokes=universe,
                changed_files=changed,
                reasons=tuple(reasons),
                context=context,
            )

        if path in FAST_ONLY_FILES or any(path.startswith(prefix) for prefix in FAST_ONLY_PREFIXES):
            reasons.append(f"{path}: fast-gate-only metadata/documentation")
            continue

        matched = False
        for prefix, smokes in PACKAGE_SMOKES.items():
            if path.startswith(prefix):
                matched = True
                selected.update(smokes)
                if smokes:
                    reasons.append(
                        f"{path}: {prefix.rstrip('/').split('/')[-1]} -> "
                        + ", ".join(sorted(smokes))
                    )
                else:
                    reasons.append(
                        f"{path}: salus_evaluation has no owned runtime smoke; "
                        "fast gate covers build/lint/unit tests"
                    )
                break
        if not matched:
            unknown.append(path)

    if unknown:
        reasons.extend(f"{path}: unclassified path -> FULL CI fallback" for path in unknown)
        return Selection(
            classification="FULL",
            full_ci=True,
            smokes=universe,
            changed_files=changed,
            reasons=tuple(reasons),
            context=context,
        )

    selected.intersection_update(universe)
    if selected:
        owners = sorted(
            {
                prefix.rstrip("/").split("/")[-1]
                for path in changed
                for prefix in PACKAGE_SMOKES
                if path.startswith(prefix)
            }
        )
        return Selection(
            classification="TARGETED:" + ",".join(owners),
            full_ci=False,
            smokes=frozenset(selected),
            changed_files=changed,
            reasons=tuple(reasons),
            context=context,
        )

    return Selection(
        classification="FAST_GATE_ONLY",
        full_ci=False,
        smokes=frozenset(),
        changed_files=changed,
        reasons=tuple(reasons),
        context=context,
    )


def smoke_groups(selection: Selection) -> list[dict[str, str]]:
    selected, _ = _smoke_lists(selection)
    if selection.context == "pr":
        return [{"id": "essential-ros", "scenarios": " ".join(selected)}] if selected else []
    if selection.context == "full":
        return [{"id": name, "scenarios": name} for name in selected]
    # Alternate in registry order to separate integration and navigation.
    return [
        {"id": f"group-{i + 1}", "scenarios": " ".join(selected[i::2])}
        for i in range(min(2, len(selected)))
    ]


def outputs(selection: Selection) -> dict[str, str]:
    selected, _ = _smoke_lists(selection)
    if selection.context == "pr" and selection.full_ci and not selected:
        raise ValueError("A protected PR must run the Humble job")
    data = {
        "run_build": str(selection.context != "pr" or selection.full_ci).lower(),
        "run_build_unit": str(selection.context != "pr").lower(),
        "group_matrix": json.dumps({"include": smoke_groups(selection)}, separators=(",", ":")),
        "classification": selection.classification,
        "full_ci": str(selection.full_ci).lower(),
        "run_simulation_core": str(selection.run_simulation_core).lower(),
        "run_navigation_missions": str(selection.run_navigation_missions).lower(),
        "run_smokes": str(bool(selection.smokes)).lower(),
        "smoke_matrix": json.dumps(
            {
                "include": [{"id": smoke} for smoke in selected]
            },
            separators=(",", ":"),
        ),
    }
    for smoke in selection.universe:
        data[f"smoke_{smoke}"] = str(smoke in selection.smokes).lower()
    return data


def _write_github_output(path: str, selection: Selection) -> None:
    with open(path, "a", encoding="utf-8") as handle:
        for key, value in outputs(selection).items():
            handle.write(f"{key}={value}\n")


def _write_summary(path: str, selection: Selection) -> None:
    selected, skipped = _smoke_lists(selection)
    with open(path, "a", encoding="utf-8") as handle:
        handle.write("## Change-aware CI selection\n\n")
        handle.write(f"- Classification: {selection.classification}\n")
        handle.write(f"- FULL CI fallback: {str(selection.full_ci).lower()}\n")
        handle.write(f"- Build required: {outputs(selection)['run_build']}\n")
        for group in smoke_groups(selection):
            handle.write(f"- {group['id']}: {group['scenarios']}\n")
        handle.write("- Selected smokes: " + (", ".join(selected) or "_none_") + "\n")
        handle.write("- Skipped smokes: " + (", ".join(skipped) or "_none_") + "\n\n")
        handle.write("### Changed files\n\n")
        if selection.changed_files:
            for changed in selection.changed_files:
                handle.write(f"- {changed}\n")
        else:
            handle.write("- _none available_\n")
        handle.write("\n### Reasons\n\n")
        for reason in selection.reasons:
            handle.write(f"- {reason}\n")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--files", type=Path, help="newline-separated changed-file list")
    parser.add_argument("--full-reason", help="force FULL CI with this reason")
    parser.add_argument("--context", choices=PARTICIPATION_CONTEXTS, default="pr")
    parser.add_argument("--github-output", default=os.environ.get("GITHUB_OUTPUT"))
    parser.add_argument("--github-step-summary", default=os.environ.get("GITHUB_STEP_SUMMARY"))
    parser.add_argument("--json", action="store_true", help="print selection as JSON")
    args = parser.parse_args()

    paths: list[str] = []
    if args.files:
        paths = args.files.read_text(encoding="utf-8").splitlines()

    selection = classify(
        paths,
        context=args.context,
        force_full_reason=args.full_reason,
    )

    print(f"[ci-selector] classification={selection.classification}")
    print(f"[ci-selector] full_ci={str(selection.full_ci).lower()}")
    print("[ci-selector] changed files:")
    for path in selection.changed_files or ("<none>",):
        print(f"  - {path}")
    print("[ci-selector] selected smokes:")
    selected, skipped = _smoke_lists(selection)
    for name in selected or ["<none>"]:
        print(f"  - {name}")
    print("[ci-selector] skipped smokes:")
    for name in skipped or ["<none>"]:
        print(f"  - {name}")
    print("[ci-selector] reasons:")
    for reason in selection.reasons:
        print(f"  - {reason}")

    if args.github_output:
        _write_github_output(args.github_output, selection)
    if args.github_step_summary:
        _write_summary(args.github_step_summary, selection)
    if args.json:
        print(
            json.dumps(
                {
                    **outputs(selection),
                    "changed_files": selection.changed_files,
                    "reasons": selection.reasons,
                    "selected_smokes": selected,
                    "skipped_smokes": skipped,
                },
                indent=2,
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
