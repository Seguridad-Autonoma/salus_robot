"""Inspect the steering PID through the controller that owns the UART."""
import argparse
from collections import deque
import json
from pathlib import Path
import struct
import time

import rclpy
from nav_msgs.msg import Path as NavPath
from rclpy.qos import qos_profile_sensor_data
from salus_control.steering_curvature import PlanFilter, TrialPlan, WINDOWS_MS
from salus_control import steering_observer
from salus_control.continuous_patrol import loop_identity
from salus_control.rpy_esp32_comms.steering_wire import absolute_pi, centi_gain, pair_trial
from salus_control.steering_recovery import PatrolRecovery, SensorPause
from salus_interfaces.msg import CmdVelFinal, DriveTelemetry, NavTelemetry
from salus_interfaces.srv import SteeringMaintenance
from std_msgs.msg import String


class Observer:
    def __init__(self, node, executor=None):
        self.executor = executor
        self.node = node
        if executor is None:
            self.client = node.create_client(
                SteeringMaintenance, "/controller/steering_maintenance")
        self.continuous = None
        self.loop_id = None
        self.recovery = None
        self.sensor_pause = None
        self.drive = None
        self.navigation = None
        self.commands = deque(maxlen=1400)
        self.final = deque(maxlen=1400)
        self.subscriptions = [
            node.create_subscription(
                DriveTelemetry, "/controller/drive_telemetry", self.on_drive, 10
            ),
            node.create_subscription(
                NavTelemetry, "/nav_command_server/telemetry", self.on_navigation, 10
            ),
            node.create_subscription(CmdVelFinal, "/cmd_vel_final", self.on_final, 10),
            node.create_subscription(String, "/controller/telemetry", self.on_controller, 10),
        ]

    def wait_for_mission_service(self):
        # Discovery must not starve telemetry on the private executor.
        deadline = time.monotonic() + 1
        while not self.patrol_client.service_is_ready():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError("patrol state unavailable")
            self.wait(min(.05, remaining))

    def patrol_identity(self):
        from salus_interfaces.srv import GetPatrolMissionState, GetRouteMissionState
        service = GetRouteMissionState if self.loop_id else GetPatrolMissionState
        kind = "route" if self.loop_id else "patrol"
        if not hasattr(self, "patrol_client"):
            self.patrol_client = self.node.create_client(
                service, f"/route_executor/get_{kind}_mission_state")
        self.wait_for_mission_service()
        future = self.patrol_client.call_async(service.Request())
        self.executor.spin_until_future_complete(future, timeout_sec=1)
        if not future.done():
            self.patrol_client.remove_pending_request(future)
            raise RuntimeError("patrol query timed out")
        m = future.result()
        if self.loop_id:
            return loop_identity(m, self.loop_id)
        if (not m or not m.ok or not m.active or m.low_battery_active
                or m.return_home_requested or m.return_home_active or not m.mission_id):
            raise RuntimeError("active patrol not confirmed")
        return m.mission_id

    def subscribe_plan(self, window_ms, recover):
        self.recover_plan = recover
        self.plan = TrialPlan(window_ms) if recover else PlanFilter(window_ms)
        self.subscriptions.append(self.node.create_subscription(
            NavPath, "/received_global_plan", self.on_plan, qos_profile_sensor_data))

    def on_plan(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - stamp) * 1e-9
        points = ((p.pose.position.x, p.pose.position.y) for p in msg.poses)
        now = time.monotonic()
        result = self.plan.update(points, now, stamp, age, msg.header.frame_id)
        if self.recovery:
            self.recovery.plan(result, now - age)
        if self.continuous:
            self.continuous.plan(result, now - age)

    def active_code(self):
        if not self.final:
            raise RuntimeError("no final command")
        stamp, speed, _, brake, source = self.final[-1]
        if source != 1 or brake or not speed > 0:
            raise RuntimeError("autonomous forward command lost")
        if self.recovery and self.recovery.pause_enabled:
            if self.recovery.command_paused(time.monotonic()):
                return 255
        elif not 0 <= time.time() - stamp <= 0.2:
            raise RuntimeError("autonomous forward command lost")
        return self.plan.code(time.monotonic())

    def on_drive(self, message):
        if self.continuous:
            now = time.monotonic()
            stamp = message.stamp.sec + message.stamp.nanosec * 1e-9
            self.continuous.timing["drive_dispatch_ms"] = (time.time() - stamp) * 1000
            self.continuous.drive(now, message)
        if self.sensor_pause:
            self.sensor_pause.drive(time.monotonic(), message)
        if self.recovery:
            self.recovery.drive(time.monotonic(), message)
        self.drive = time.monotonic(), message

    def on_navigation(self, message):
        if self.continuous:
            self.continuous.navigation(time.monotonic(), message)
        if self.sensor_pause:
            self.sensor_pause.navigation(message)
        if self.recovery:
            self.recovery.navigation(time.monotonic(), message)
        self.navigation = time.monotonic(), message

    def on_final(self, message):
        if self.continuous:
            self.continuous.command(time.monotonic(), message)
        if self.sensor_pause:
            self.sensor_pause.command(message)
        if self.recovery:
            self.recovery.command(time.monotonic(), message)
        self.final.append((time.time(), message.twist.linear.x, message.twist.angular.z,
                           message.brake_pct, message.source))

    def on_controller(self, message):
        data = json.loads(message.data)
        if self.continuous:
            now = time.monotonic()
            published = data.get("timestamp")
            if isinstance(published, (int, float)):
                self.continuous.timing["link_dispatch_ms"] = (time.time() - published) * 1000
            self.continuous.link(now, data.get("telemetry"))
        stamp = data.get("timestamp", time.time())
        self.commands.append((stamp, data.get("requested_auto_command")))

    def wait(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            timeout = min(0.05, max(0.0, until - time.monotonic()))
            if self.executor is None:
                rclpy.spin_once(self.node, timeout_sec=timeout)
            else:
                started = time.monotonic()
                self.executor.spin_once(timeout_sec=timeout)
                elapsed = time.monotonic() - started
                if self.continuous and elapsed > .075:
                    self.continuous.timing.update(
                        slow_spin_start_s=started, slow_spin_ms=elapsed * 1000)

    def request(self, operation, payload=b""):
        req = SteeringMaintenance.Request()
        req.operation = operation
        req.payload = list(payload)
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            future = self.client.call_async(req)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=0.5)
            if not future.done() or future.result() is None:
                self.client.remove_pending_request(future)
                raise RuntimeError("controller steering service did not answer")
            response = future.result()
            if not response.ok:
                if (getattr(self, "priority_stop", False) and not req.ticket
                        and response.error == "steering UART transaction already pending"):
                    self.wait(0.03)
                    continue
                if (operation == steering_observer.CONFIGURE and req.ticket
                        and response.error == (
                            f"steering UART ticket {req.ticket}: not sent before dispatch deadline"
                        )):
                    raise steering_observer.NotDispatched(response.error)
                if (self.continuous and operation == steering_observer.CONFIGURE and req.ticket
                        and response.error ==
                        f"steering UART ticket {req.ticket}: patrol motion ineligible"):
                    raise steering_observer.MotionIneligible(response.error)
                raise RuntimeError(response.error)
            if not response.pending:
                return bytes(response.payload)
            req.ticket = response.ticket
            self.wait(0.045)
        raise RuntimeError("steering transaction timed out")

    def check_autonomous(self, *, start=False):
        now = time.monotonic()
        if self.drive is None or self.navigation is None:
            raise RuntimeError("autonomous and drive telemetry are required")
        drive_stamp, drive = self.drive
        nav_stamp, nav = self.navigation
        if (now - drive_stamp > 0.4 or now - nav_stamp > 0.5 or not drive.fresh
                or (not drive.steer_valid and (start or self.sensor_pause is None))
                or not drive.drive_enabled or drive.estop
                or not nav.goal_active or nav.manual_enabled or nav.collision_stop_active):
            raise RuntimeError("autonomous steering trial eligibility lost")
        if start:
            recent = [x for x in self.final if time.time() - x[0] < 1.2]
            if (len(recent) < 8 or recent[-1][0] - recent[0][0] < 0.7
                    or any(source != 1 or speed < 0.65 or abs(omega) > 0.16 or brake
                           for _, speed, omega, brake, source in recent)):
                raise RuntimeError("select a stable straight stretch before applying a profile")


def checked(raw):
    if len(raw) != 8 or raw[0]:
        raise RuntimeError(f"ESP32 rejected operation (response {raw.hex()})")
    return raw


def profile(raw):
    kp, ki, kd = struct.unpack_from("<HHH", checked(raw), 1)
    return dict(kp=kp / 100, ki=ki / 100, kd=kd / 100, temporary=bool(raw[7]))


def status(raw):
    checked(raw)
    return dict(capture=["off", "armed", "capturing", "frozen"][raw[1]], samples=raw[2],
                trigger_index=raw[3], cycle=int.from_bytes(raw[4:6], "little"),
                profile_result=raw[6], temporary=bool(raw[7]))


def arm_capture(observer, trigger):
    trigger_mask = {"manual": 0, "neutral": 1, "reverse": 2, "both": 3}
    checked(observer.request(1, bytes([trigger_mask[trigger]])))


def capture_anchor(observer):
    sent = time.time()
    position = status(observer.request(0))
    received = time.time()
    return sent, received, position, list(observer.commands), list(observer.final)


def add_detail(observer, samples):
    elapsed = 0
    previous = None
    for i, sample in enumerate(samples):
        raw = observer.request(3, bytes([128 + i]) + b"DT")
        cycle, tick, requested = struct.unpack("<HIh", raw)
        if cycle != sample["cycle"] or abs(requested) > 10000:
            raise RuntimeError("missing or inconsistent PWM detail, buffer retained")
        delta = None if previous is None else (tick - previous) & 0xffffffff
        if delta == 0 or (delta and delta >= 0x80000000):
            raise RuntimeError("invalid PID clock sequence")
        previous = tick
        elapsed += delta or 0
        sample.update(esp_start_us=tick, elapsed_us=elapsed, interval_us=delta,
                      requested_pwm_percent=requested / 100)


def download(observer, output, *, pair=None, anchor=None, detail=False):
    sent, received, position, commands, final = anchor or capture_anchor(observer)
    if position["capture"] != "frozen":
        raise RuntimeError("no completed capture")
    gains = profile(observer.request(10))
    revision = observer.request(11).decode("ascii")
    if pair:
        # Opcode 10 returns gains only. The temporary bit comes from opcode 0
        # while the trial is still active and the buffer already frozen.
        gains["temporary"] = position["temporary"]
        if revision != pair["revision"] or gains != pair["applied"]:
            raise RuntimeError("trigger profile or revision mismatch, buffer retained")
    samples = []
    for index in range(position["samples"]):
        raw = observer.request(3, bytes([index]))
        cycle, target, measured, pwm, flags = struct.unpack("<HHHbB", raw)
        if flags & 0x80:
            raise RuntimeError("capture changed before download completed")
        age = (position["cycle"] - cycle) & 0xFFFF
        samples.append({
            "cycle": cycle,
            "approximate_unix_s": (sent + received) / 2 - age * 0.03,
            "target_sensor_deg": target / 100,
            "measured_sensor_deg": None if measured == 65535 else measured / 100,
            "pwm_percent": pwm,
            "flags": flags,
        })
    if pair and (len(samples) != 128 or position["trigger_index"] != 64 or any(
            (s["cycle"] - samples[0]["cycle"]) % 65536 != i or abs(s["pwm_percent"]) > 100
            for i, s in enumerate(samples))):
        raise RuntimeError("incomplete or inconsistent PWM window, buffer retained")
    if detail:
        add_detail(observer, samples)
    with Path(output).open("x") as out:
        json.dump({
            **({"pair_trial": pair} if pair else {}),
            "wire_version": 1,
            "firmware_revision": revision,
            "capture": position,
            "profile_at_trigger": gains,
            "clock_anchor_request_unix_s": sent,
            "clock_anchor_reply_unix_s": received,
            "samples": samples,
            "jetson_commands": commands,
            "final_commands": final,
        }, out, indent=2)


def capture(observer, args):
    arm_capture(observer, args.trigger)
    if args.trigger == "manual":
        observer.wait(2)
        checked(observer.request(2))
    until = time.monotonic() + args.wait
    while time.monotonic() < until:
        if status(observer.request(0))["capture"] == "frozen":
            download(observer, args.output, detail=args.detalle)
            return
        observer.wait(0.25)
    checked(observer.request(4))
    raise RuntimeError("capture trigger did not complete")


def run_trial(observer, args):
    absolute = args.operation == "probar-pi"
    paired = absolute or args.operation == "probar-par"
    detail = getattr(args, "detalle", False)
    pair = anchor = triggered = None
    if paired and args.capture is not None:
        if args.seconds < 7 or not str(args.capture):
            raise ValueError("paired PWM capture requires an output and at least 7 seconds")
        path = Path(args.capture)
        if path.exists() or path.is_symlink():
            raise FileExistsError(path)
        if not path.parent.is_dir():
            raise ValueError("capture directory missing")
        if (status(observer.request(0))["capture"] != "off"
                or steering_observer.state(observer.request)["mode"]):
            raise RuntimeError("capture or friction observer occupied")
        pair = dict(revision=observer.request(11).decode("ascii"))
    if paired:
        payload = (absolute_pi(3, args.kp, args.ki, args.seconds) if absolute
                   else pair_trial(args.kp, args.ki, args.seconds))
        previous = profile(observer.request(5))
        if absolute and previous["kd"] != 0:
            raise RuntimeError("absolute PI requires Kd zero")
        if previous["temporary"] or previous["kp"] <= 0 or (not absolute and previous["ki"] <= 0):
            raise RuntimeError("a stable positive baseline is required")
    else:
        payload = struct.pack("<BbB", int(args.coefficient == "ki"), args.percent, args.seconds)
    observer.wait(1.2)
    observer.check_autonomous(start=True)
    changed = False
    try:
        changed = True
        checked(observer.request(6, payload))
        result = status(observer.request(0))
        if not result["temporary"] or result["profile_result"]:
            raise RuntimeError("profile was not applied at the PID boundary")
        applied = profile(observer.request(5))
        if paired:
            if not applied["temporary"] or applied["kd"] != previous["kd"]:
                raise RuntimeError("unexpected temporary PI state")
            for key in ("kp", "ki"):
                value = getattr(args, key)
                target = value / 100 if absolute else previous[key] * (1 + value / 100)
                if abs(applied[key] - target) > (0 if absolute else .011):
                    raise RuntimeError("unexpected temporary PI pair")
        print(json.dumps(applied), flush=True)
        if pair:
            pair.update(applied=applied, baseline=previous, confirmed_unix_s=time.time())
            arm_capture(observer, "manual")
            armed = time.monotonic()
        elif args.capture:
            arm_capture(observer, "both")
        until = time.monotonic() + args.seconds
        while time.monotonic() < until:
            observer.wait(0.35)
            observer.check_autonomous()
            renewal = observer.request(9)
            if renewal[0] == 3:
                break
            checked(renewal)
            # One short request per renewal. No bulk reads under temporary gains.
            if pair and triggered is None and time.monotonic() - armed >= 2.1:
                checked(observer.request(2))
                triggered = time.monotonic()
            elif (pair and triggered is not None and anchor is None
                  and time.monotonic() - triggered >= 2.1):
                anchor = capture_anchor(observer)
                if not anchor[2]["temporary"] or anchor[2]["capture"] != "frozen":
                    raise RuntimeError("PWM window not confirmed under temporary PI")
    finally:
        if changed:
            checked(observer.request(7))
            if paired:
                restored = profile(observer.request(5))
                if restored != previous:
                    raise RuntimeError("PI baseline restoration not confirmed")
                print(json.dumps({"restored": restored}), flush=True)
    if pair:
        if anchor is None:
            raise RuntimeError("trial ended before PWM confirmation")
        pair.update(restored=restored, restoration_confirmed_unix_s=time.time())
        download(observer, args.capture, pair=pair, anchor=anchor, detail=detail)
    elif args.capture:
        download(observer, args.capture, detail=detail)


def stored_profile(observer):
    raw = observer.request(5, b"NV")
    if len(raw) != 8 or raw[7] != ord("N"):
        raise RuntimeError("firmware does not support persistent PI readback")
    return profile(raw[:7] + bytes(1))


def check_pwm(observer, initial):
    """Probe the current board without arming, changing profiles or clearing RAM."""
    stored_profile(observer)  # NV readback identifies the detailed v1 extension.
    gains = profile(observer.request(5))
    mode = steering_observer.state(observer.request)["mode"]
    if mode or initial["temporary"] or gains["temporary"]:
        raise RuntimeError("active steering session, preserve it")
    if initial["capture"] != "off":
        raise RuntimeError("capture buffer occupied, preserve it")
    return dict(initial, gains=gains, pwm_diagnostics="ready")


def persist_pi(observer, args):
    restore = args.operation == "restaurar-fabrica"
    kp, ki = (600, 600) if restore else (args.kp, args.ki)
    payload = absolute_pi(5 if restore else 4, kp, ki)
    stored_profile(observer)
    observer.wait(1.2)
    now = time.monotonic()
    if not observer.drive or not observer.navigation:
        raise RuntimeError("missing telemetry")
    td, drive = observer.drive
    tn, nav = observer.navigation
    if (now - td > .4 or now - tn > .5 or not drive.fresh or not drive.speed_valid
            or drive.drive_enabled or not drive.estop or drive.brake_applied_pct != 100
            or not abs(drive.speed_mps_measured) < .025 or nav.goal_active or nav.manual_enabled):
        raise RuntimeError("park with stop and brake applied, manual and navigation off")
    checked(observer.request(6, payload))
    for _ in range(5):
        result = status(observer.request(0))
        if result["profile_result"] != 2:
            break
        observer.wait(.1)
    expected = dict(kp=kp / 100, ki=ki / 100, kd=0., temporary=False)
    if (result["profile_result"] or result["temporary"] or stored_profile(observer) != expected
            or profile(observer.request(5)) != expected):
        raise RuntimeError("verify stored and active profiles before rearming")
    print(json.dumps({"active_and_stored": expected}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="operation", required=True)
    for op in ("estado", "leer-perfil", "revertir", "guardar", "desarmar"):
        sub.add_parser(op)
    sub.add_parser("comprobar-pwm")
    sub.add_parser("estado-observador")
    sub.add_parser("detener-observador")
    passive = sub.add_parser("observar-friccion")
    passive.add_argument("mode", choices=steering_observer.MODES)
    passive.add_argument("--seconds", type=int, choices=range(1, 61), default=10)
    sub.add_parser("pid-original")
    patrol = sub.add_parser("compensar-patrulla")
    patrol.add_argument("--plan-ms", type=int, choices=WINDOWS_MS, default=400)
    patrol.add_argument("--recuperar-vencimiento", action="store_true",
                        help="Allow supervised recovery after isolated v4 expiry")
    patrol.add_argument("--recuperar-sensor", action="store_true",
                        help="Pause for an isolated sensor dropout on compatible firmware")
    patrol.add_argument("--continuo", action="store_true",
                        help="Keep supervised mode across verified normal patrol stops")
    patrol.add_argument("--ruta-bucle", metavar="ID",
                        help="Pin continuous mode to a standalone route loop mission ID")
    patrol.set_defaults(mode="patrulla", seconds=None, reactivar=True)
    active = sub.add_parser("compensar-curvatura")
    active.add_argument("--seconds", type=int, choices=range(1, 61), required=True)
    active.add_argument("--plan-ms", type=int, choices=WINDOWS_MS, default=150)
    active.add_argument("--reactivar", action="store_true",
                        help="Resume only after two new plans within the same trial")
    active.set_defaults(mode="adaptativa")
    timing = sub.add_parser("medir-tiempo")
    timing.add_argument("action", choices=("inicio", "fin"))
    arm_only = sub.add_parser("armar")
    arm_only.add_argument("--trigger", choices=("neutral", "reverse", "both"), default="both")
    sub.add_parser("disparar")
    read = sub.add_parser("descargar")
    read.add_argument("output")
    arm = sub.add_parser("capturar")
    arm.add_argument("output")
    arm.add_argument("--trigger", choices=("manual", "neutral", "reverse", "both"), default="both")
    arm.add_argument("--wait", type=float, default=20.0)
    trial = sub.add_parser("probar-perfil")
    trial.add_argument("coefficient", choices=("kp", "ki"))
    trial.add_argument("percent", type=int, choices=range(-10, 11))
    trial.add_argument("--capture")
    trial.add_argument("--seconds", type=int, choices=range(1, 61), default=20)
    pair = sub.add_parser("probar-par")
    for key in ("kp", "ki"):
        pair.add_argument("--" + key, type=int, required=True,
                          choices=[i for i in range(-10, 11) if i], help="signed percent")
    pair.add_argument("--seconds", type=int, choices=range(1, 61), default=20)
    pair.add_argument("--capture", help="save a 128-cycle PWM window after rollback")
    absolute = sub.add_parser("probar-pi")
    absolute.add_argument("--seconds", type=int, choices=range(1, 61), default=20)
    absolute.add_argument("--capture")
    commit = sub.add_parser("guardar-pi")
    sub.add_parser("leer-guardado")
    sub.add_parser("restaurar-fabrica")
    for command in (absolute, commit):
        command.add_argument("--kp", type=centi_gain, required=True)
        command.add_argument("--ki", type=centi_gain, required=True)
    for command in (absolute, pair, trial, read, arm):
        command.add_argument("--detalle", action="store_true")
    args = parser.parse_args()
    if getattr(args, "detalle", False) and hasattr(args, "capture") and not args.capture:
        parser.error("--detalle requires --capture for PI trials")
    if getattr(args, "percent", None) == 0:
        parser.error("profile delta must be nonzero")

    if getattr(args, "ruta_bucle", None) is not None and (
            not args.continuo or not args.ruta_bucle.strip()):
        parser.error("--ruta-bucle requires --continuo and a nonempty mission ID")
    from .local_patrol import supervise
    try:
        if getattr(args, "continuo", False):
            return supervise(args.plan_ms, args.ruta_bucle)
        if args.operation in ("pid-original", "detener-observador"):
            supervise()
    except (RuntimeError, OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    rclpy.init(args=[])
    node = rclpy.create_node("steering_maintenance_cli")
    try:
        observer = Observer(node)
        if not observer.client.wait_for_service(timeout_sec=3):
            raise RuntimeError("steering maintenance service is unavailable")
        observer.priority_stop = args.operation == "pid-original"
        revision = observer.request(11).decode("ascii")
        initial = status(observer.request(0))
        initial["firmware_revision"] = revision
        if args.operation == "comprobar-pwm":
            print(json.dumps(check_pwm(observer, initial)))
            return
        if args.operation in ("leer-perfil", "estado-observador", "armar", "disparar",
                              "desarmar", "capturar", "descargar"):
            # Older pinned boards can ignore NV and still provide base captures.
            observer.request(5, b"NV")
        if args.operation == "estado":
            print(json.dumps(initial))
        elif args.operation == "estado-observador":
            print(json.dumps(steering_observer.state(observer.request)))
        elif args.operation == "pid-original":
            result = steering_observer.stop(observer.request)
            if initial["temporary"]:
                checked(observer.request(7))
            gains = profile(observer.request(5))
            if gains["temporary"] or steering_observer.state(observer.request)["mode"]:
                raise RuntimeError("base PI not confirmed")
            print(json.dumps(dict(state=result, gains=gains, firmware_revision=revision)))
        elif args.operation == "detener-observador":
            print(json.dumps(steering_observer.stop(observer.request)))
        elif args.operation in (
            "observar-friccion", "compensar-curvatura", "compensar-patrulla"
        ):
            if args.operation != "observar-friccion":
                observer.subscribe_plan(args.plan_ms, args.reactivar)
            if initial["temporary"]:
                raise RuntimeError("temporary gain trial active")
            if getattr(args, "recuperar_sensor", False):
                observer.sensor_pause = SensorPause()
            if getattr(args, "recuperar_vencimiento", False):
                observer.recovery = PatrolRecovery()
                observer.initial_revision = revision.encode("ascii")
            print(json.dumps(steering_observer.observe(observer, args.mode, args.seconds)))
        elif args.operation == "medir-tiempo":
            raw = checked(observer.request(12, bytes([int(args.action == "fin")])))
            if args.action == "fin":
                samples, deadlines, max_us = struct.unpack_from("<HHH", raw, 1)
                print(json.dumps(dict(
                    samples=samples, missed_deadlines=deadlines, max_us=max_us,
                    p99_upper_us=None if raw[7] == 63 else (raw[7] + 1) * 100,
                )))
        elif args.operation == "leer-perfil":
            print(json.dumps(profile(observer.request(5))))
        elif args.operation == "armar":
            arm_capture(observer, args.trigger)
        elif args.operation == "disparar":
            checked(observer.request(2))
        elif args.operation == "descargar":
            download(observer, args.output, detail=args.detalle)
        elif args.operation == "capturar":
            capture(observer, args)
        elif args.operation == "leer-guardado":
            print(json.dumps(stored_profile(observer)))
        elif args.operation in ("guardar-pi", "restaurar-fabrica"):
            persist_pi(observer, args)
        elif args.operation in ("probar-perfil", "probar-par", "probar-pi"):
            run_trial(observer, args)
        elif args.operation == "guardar":
            checked(observer.request(8))
            result = status(observer.request(0))
            if result["profile_result"] or result["temporary"]:
                raise RuntimeError("ESP32 did not confirm persistence with traction inhibited")
            print(json.dumps(profile(observer.request(5))))
        else:
            checked(observer.request(7 if args.operation == "revertir" else 4))
    except (RuntimeError, OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    finally:
        node.destroy_node()
        rclpy.shutdown()
