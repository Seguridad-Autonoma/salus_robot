"""Operator-run PWM field recorder. Never publishes motion or selects a PI profile."""
import argparse
import json
import math
import os
from pathlib import Path
import time

TOPICS = (
    "/controller/telemetry", "/controller/drive_telemetry", "/cmd_vel_final",
    "/cmd_vel_safe", "/nav_command_server/telemetry", "/received_global_plan",
    "/plan", "/odometry/local", "/odometry/global", "/wheel/odometry", "/imu/data", "/rosout",
)


def authorize(position, mode):
    if mode or position["temporary"] or position["capture"] != "off":
        raise RuntimeError("channel or buffer occupied; preserve previous capture")


def summarize(data):
    samples = data["samples"]
    p = data["capture"]
    n = len(samples)
    if (p["capture"] != "frozen" or not 64 <= n <= 128 or p["samples"] != n
            or p["trigger_index"] != n - 64):
        raise ValueError("inconsistent buffer")
    if any((s["cycle"] - samples[0]["cycle"]) % 65536 != i or
           not -100 <= s["pwm_percent"] <= 100 or s["flags"] & 0x80
           for i, s in enumerate(samples)):
        raise ValueError("cycle gap, invalid PWM or overwritten buffer")
    pwm = [s["pwm_percent"] for s in samples]
    return dict(count=n, seconds_nominal=.03*n, start=samples[0]["approximate_unix_s"],
                end=samples[-1]["approximate_unix_s"],
                anchor_rtt_ms=1000*(data["clock_anchor_reply_unix_s"] -
                                    data["clock_anchor_request_unix_s"]),
                usable=sum(s["flags"] == 3 and s["measured_sensor_deg"] is not None
                           for s in samples),
                pwm_min=min(pwm), pwm_max=max(pwm),
                pwm_rms=math.sqrt(sum(v*v for v in pwm)/n))


def save_verified(client, path, revision, download):
    # download() uses exclusive creation. Never clear RAM on failure.
    download(client, path)
    with path.open("rb") as stream:
        data = json.load(stream)
        os.fsync(stream.fileno())
    report = summarize(data)
    if data["firmware_revision"] != revision:
        raise RuntimeError("firmware changed during download")
    print(path, json.dumps(report), flush=True)
    return report


def check_bag(directory):
    # Only use a recorder created explicitly for this session.
    if not any(p.stat().st_size > 0 for p in (directory/"registro").glob("*.db3")):
        raise RuntimeError("recording not started")
    if (directory/"registro"/"metadata.yaml").exists():
        raise RuntimeError("recording already closed")
    pid = int((directory/"bag.pid").read_text())
    if str(directory/"registro").encode() not in Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0"):
        raise RuntimeError("recorder missing")


def run(client, args):
    from salus_control import steering_maintenance_cli as cli
    from salus_control.steering_observer import state

    expected = args.revision
    for i in range(args.count):
        revision = client.request(11).decode("ascii")
        if expected is None:
            expected = revision
        if revision != expected:
            raise RuntimeError("unexpected ESP32 firmware revision")
        client.request(5, b"NV")
        sent = time.time()
        position = cli.status(client.request(0))
        received = time.time()
        mode = state(client.request)["mode"]
        path = args.directory / f"pwm-{time.time_ns()}.json"
        if args.action == "fetch":
            if mode or position["capture"] != "frozen":
                raise RuntimeError("wait for session exit and frozen capture")
            save_verified(client, path, revision, cli.download)
            return
        authorize(position, mode)
        client.wait(1.25)
        client.check_autonomous(start=True)
        check_bag(args.directory)
        with (args.directory/"anchors.jsonl").open("a") as out:
            print(json.dumps(dict(before_arm=time.time(), cycle=position["cycle"],
                                  request_unix_s=sent, reply_unix_s=received,
                                  revision=revision, action=args.action, index=i)), file=out)
        if args.action == "arm":
            cli.arm_capture(client, "reverse")
            print("Armed for a steering sign change. Download after session exit.", flush=True)
            return
        # Manual means a timed buffer trigger, never a manual driving command.
        cli.arm_capture(client, "manual")
        client.wait(2.1)
        cli.checked(client.request(2))
        client.wait(2.1)
        report = save_verified(client, path, revision, cli.download)
        if report["count"] != 128 or report["usable"] != 128:
            raise RuntimeError("incomplete field window; saved without rearming")
        if i+1 < args.count:
            # Only the just-downloaded, verified buffer may be reused.
            check_bag(args.directory)
            cli.checked(client.request(4))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["bag", "base", "arm", "fetch", "verify"])
    parser.add_argument("directory", type=Path)
    parser.add_argument("--count", type=int, choices=range(1, 7), default=1)
    parser.add_argument("--revision", help="optionally pin the expected firmware SHA")
    parser.add_argument("--estop-accessible", action="store_true")
    args = parser.parse_args()
    os.umask(0o077)
    args.directory = args.directory.resolve()
    if args.action == "verify":
        print(json.dumps(summarize(json.loads(args.directory.read_text())), indent=2))
        return
    if args.action == "bag":
        args.directory.mkdir(mode=0o700, parents=True, exist_ok=False)
        (args.directory/"bag.pid").write_text(str(os.getpid()))
        os.execvp("ros2", ["ros2", "bag", "record", "-d", "45", "-o",
                           str(args.directory/"registro"), *TOPICS])
    if not args.estop_accessible or (args.action != "base" and args.count != 1):
        parser.error("requires supervised operation; --count applies only to base")
    if not args.directory.is_dir():
        parser.error("missing session directory")
    import rclpy
    from salus_control.steering_maintenance_cli import Observer
    rclpy.init(args=[])
    node = rclpy.create_node("steering_pwm_recorder")
    try:
        client = Observer(node)
        if not client.client.wait_for_service(timeout_sec=3):
            raise RuntimeError("maintenance unavailable")
        run(client, args)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
