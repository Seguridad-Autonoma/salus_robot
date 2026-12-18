"""Run isolated registered scenarios sequentially, preserving every failure."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import time


def run_group(scenarios, context):
    if not scenarios or len(set(scenarios)) != len(scenarios):
        raise ValueError("Expected distinct scenarios in a non-empty group")
    failed = []
    for scenario in scenarios:
        start = time.monotonic()
        print(f"::group::{scenario}", flush=True)
        result = subprocess.run([
            sys.executable, "tools/run_registered_smoke.py", scenario, "--context", context
        ])
        print("::endgroup::", flush=True)
        if result.returncode:
            failed.append(scenario)
            print(f"::error::{scenario} failed with exit code {result.returncode}")
        status = "FAIL" if result.returncode else "PASS"
        line = f"- {scenario} · {status} · {time.monotonic() - start:.1f} s"
        print(line, flush=True)
        if os.environ.get("GITHUB_STEP_SUMMARY"):
            with Path(os.environ["GITHUB_STEP_SUMMARY"]).open("a") as summary:
                print(line, file=summary)
    return int(bool(failed))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--context", choices=("ci", "manual"), required=True)
    parser.add_argument("scenarios", nargs="+")
    args = parser.parse_args()
    sys.exit(run_group(args.scenarios, args.context))
