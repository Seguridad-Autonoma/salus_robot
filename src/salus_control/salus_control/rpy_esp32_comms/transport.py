from __future__ import annotations

import os
import re
import secrets
import threading
import time
from dataclasses import dataclass
from typing import Optional

import serial

from .controller import CommandState, DEFAULT_MAX_SPEED_MPS, DEFAULT_MAX_REVERSE_MPS
from .protocol import EspFrameParser, decode_transport_frame, encode_pi_frame
from .sensor_history import History, decode_health
from .protocol import HEALTH_HEADER, STEERING_HEADER, TRACE_HEADER
from .steering_trace import SteeringHistory, decode_steering
from .traction_trace import TraceHistory, decode_trace
from .telemetry import BatteryTelemetry, Telemetry
from ..steering_observer import CONFIGURE, STATUS, STOP, decode_state
from .steering_wire import (OTA_OPS, RESPONSE_HEADER, decode_response, encode_request,
                            pwm_diagnostic_request)


@dataclass(slots=True)
class CommsStats:
    tx_frames_ok: int = 0
    tx_errors: int = 0
    rx_frames_ok: int = 0
    rx_control_frames_ok: int = 0
    rx_battery_frames_ok: int = 0
    rx_crc_errors: int = 0
    rx_parse_drops: int = 0


@dataclass(slots=True)
class SteeringTransaction:
    ticket: int
    operation: int
    frame: bytes
    deadline: float
    send_by: float
    patrol: bool = False
    sent: bool = False
    result: bytes | None = None
    failure: str = ""
    brake_probe: bool = False


class CommsClient:
    def __init__(
        self,
        port: str = "/dev/serial0",
        baud: int = 115200,
        tx_hz: float = 50.0,
        max_speed_mps: float = DEFAULT_MAX_SPEED_MPS,
        max_reverse_mps: float = DEFAULT_MAX_REVERSE_MPS,
    ) -> None:
        if tx_hz <= 0:
            raise ValueError("tx_hz must be > 0")

        self.port = port
        self.baud = int(baud)
        self.tx_hz = float(tx_hz)
        self.tx_period_s = 1.0 / self.tx_hz

        self._state = CommandState(
            max_speed_mps=float(max_speed_mps),
            max_reverse_mps=float(max_reverse_mps),
        )
        self._state_lock = threading.Lock()
        self._producer_at = None
        self._history = History()
        self._diagnostic_boot = None
        self._trace = TraceHistory()
        self._steering_trace = SteeringHistory()
        self._history_lock = threading.Lock()

        self._latest_telemetry: Optional[Telemetry] = None
        self._telemetry_lock = threading.Lock()
        self._latest_battery_telemetry: Optional[BatteryTelemetry] = None
        self._battery_telemetry_lock = threading.Lock()

        self._stats = CommsStats()
        self._stats_lock = threading.Lock()

        self._serial: Optional[serial.Serial] = None
        self._serial_lock = threading.Lock()

        self._stop_event = threading.Event()
        self._tx_thread: Optional[threading.Thread] = None
        self._rx_thread: Optional[threading.Thread] = None

        self._running = False
        self._log_enabled = False
        self.steering_maintenance_enabled = False
        self.probe_path_brake = False
        self.path_brake_compatible = False
        self.steering_firmware_revision = b""
        self.ota_revisions: tuple[bytes, ...] = ()
        self._ota_verified_until = 0.0
        self._steering_lock = threading.Lock()
        self._steering_ticket = secrets.randbelow(65535)
        self._steering_transaction: SteeringTransaction | None = None
        self._steering_compatible = False
        self._diagnostic_revision = None
        self._pwm_verified = False
        self._observer_version = 0
        self._observer_token = None

    def _forget_steering(self) -> None:
        self._steering_compatible = False
        self._diagnostic_revision = None
        self._pwm_verified = False
        self._observer_token = None

    def _queue_brake_probe(self) -> None:
        # One read-only revision request. Never authorize OTA or steering
        # from this ticket. Use the existing TX budget and ticket deadline.
        self._steering_ticket = self._steering_ticket % 65535 + 1
        ticket = self._steering_ticket
        deadline = time.monotonic() + .85
        self._steering_transaction = SteeringTransaction(
            ticket, 11, encode_request(ticket, 11, b""), deadline, deadline, brake_probe=True)

    def start(self, *, preserve_estop: bool = False) -> None:
        if self._running:
            return

        self._set_safe_state(preserve_estop=preserve_estop)
        with self._history_lock:
            self._history.received = None
            self._trace = TraceHistory()
            self._steering_trace = SteeringHistory()

        ser = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            timeout=0.05,
            write_timeout=0.05,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
        )
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        with self._serial_lock:
            self._serial = ser

        with self._steering_lock:
            self._steering_transaction = None
            self.path_brake_compatible = False
            if self.probe_path_brake:
                self._queue_brake_probe()
            self._forget_steering()
            self._ota_verified_until = 0.0
        self._stop_event.clear()
        self._tx_thread = threading.Thread(target=self._tx_loop, name="rpy-uart-tx", daemon=True)
        self._rx_thread = threading.Thread(target=self._rx_loop, name="rpy-uart-rx", daemon=True)
        self._tx_thread.start()
        self._rx_thread.start()
        self._running = True

    def stop(self, *, preserve_estop: bool = False) -> None:
        if not self._running:
            return

        self._set_safe_state(preserve_estop=preserve_estop)
        self._stop_event.set()

        if self._tx_thread is not None:
            self._tx_thread.join(timeout=1.5)
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=1.5)

        self._send_safe_frames(3, preserve_estop=preserve_estop)

        with self._serial_lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                finally:
                    self._serial = None

        self._running = False

    def set_speed_mps(self, value: float) -> float:
        with self._state_lock:
            return self._state.set_speed_mps(float(value))

    def set_steer_pct(self, value: int) -> int:
        with self._state_lock:
            return self._state.set_steer_pct(int(value))

    def set_brake_pct(self, value: int) -> int:
        with self._state_lock:
            return self._state.set_brake_pct(int(value))

    def set_drive_enabled(self, value: bool) -> None:
        with self._state_lock:
            self._state.set_drive_enabled(bool(value))

    def set_estop(self, value: bool) -> None:
        with self._state_lock:
            self._state.set_estop(bool(value))

    def set_hazard_enabled(self, value: bool) -> None:
        with self._state_lock:
            self._state.set_hazard_enabled(bool(value))

    def set_log_enabled(self, enabled: bool) -> None:
        self._log_enabled = bool(enabled)

    def next_sensor_event(self):
        with self._history_lock:
            return self._history.pending.popleft() if self._history.pending else None

    def take_steering(self):
        with self._history_lock:
            return self._steering_trace.take(time.monotonic())

    def sensor_history(self, detail=False):
        with self._history_lock:
            result = self._history.snapshot(time.monotonic(), detail)
            if detail:
                result['traction'] = self._trace.snapshot(time.monotonic())
                if self._steering_trace.latest is not None:
                    result['steering'] = self._steering_trace.snapshot(time.monotonic())
            return result

    def take_traction(self):
        with self._history_lock:
            return self._trace.take(time.monotonic())

    def get_latest_telemetry(self) -> Optional[Telemetry]:
        with self._telemetry_lock:
            return self._latest_telemetry

    def get_latest_battery_telemetry(self) -> Optional[BatteryTelemetry]:
        with self._battery_telemetry_lock:
            return self._latest_battery_telemetry

    def get_command_state(self) -> dict:
        with self._state_lock:
            return self._state.to_dict()

    def get_stats(self) -> CommsStats:
        with self._stats_lock:
            return CommsStats(
                tx_frames_ok=self._stats.tx_frames_ok,
                tx_errors=self._stats.tx_errors,
                rx_frames_ok=self._stats.rx_frames_ok,
                rx_control_frames_ok=self._stats.rx_control_frames_ok,
                rx_battery_frames_ok=self._stats.rx_battery_frames_ok,
                rx_crc_errors=self._stats.rx_crc_errors,
                rx_parse_drops=self._stats.rx_parse_drops,
            )

    def apply_drive_command(
        self, *, drive_enabled: bool, estop: bool, speed_mps: float,
        steer_pct: int, brake_pct: int,
    ) -> None:
        with self._state_lock:
            self._state.set_drive_enabled(drive_enabled)
            self._state.set_estop(estop)
            self._state.set_speed_mps(speed_mps)
            self._state.set_steer_pct(steer_pct)
            self._state.set_brake_pct(brake_pct)
            self._producer_at = time.monotonic()

    def _set_safe_state(self, *, preserve_estop: bool = False) -> None:
        with self._state_lock:
            estop = preserve_estop and (
                self._state.estop
                or (self._state.brake_pct == 100 and not self._state.drive_enabled)
            )
            self._state.safe_reset()
            self._producer_at = None
            if estop:
                self._state.set_estop(True)
                self._state.set_brake_pct(100)

    def _state_snapshot(self) -> CommandState:
        with self._state_lock:
            # Only atomic producer updates renew the lease. Never silently
            # release an existing stop or brake when the ROS callback stalls.
            if (self._producer_at is not None
                    and time.monotonic() - self._producer_at >= 0.7):
                self._state.set_speed_mps(0.0)
                self._state.set_drive_enabled(False)
                self._state.set_steer_pct(0)
            return CommandState(**self._state.to_dict())

    def _serial_write(self, payload: bytes) -> None:
        with self._serial_lock:
            if self._serial is None or not self._serial.is_open:
                raise RuntimeError("serial not open")
            self._serial.write(payload)

    def _write_patrol_pair(self, motion: bytes, forward: bool) -> bool:
        """Consume at most one fresh ticket. Never wait for maintenance locks."""
        if not self._steering_lock.acquire(blocking=False):
            return False
        try:
            tx = self._steering_transaction
            if not tx or not tx.patrol or tx.sent or tx.failure:
                return False
            if not forward or self._stop_event.is_set():
                tx.failure = "patrol motion ineligible"
                return False
            with self._serial_lock:
                port = self._serial
                try:
                    if not port or not port.is_open or port.out_waiting:
                        return False
                    packet = motion + tx.frame
                    fd = port.fileno()
                    if self._stop_event.is_set() or time.monotonic() >= tx.send_by:
                        return False
                    count = os.write(fd, packet)
                except (OSError, serial.SerialException) as exc:
                    tx.failure = f"write failed ({type(exc).__name__})"
                    return False
                if count == len(packet):
                    tx.sent = True
                else:
                    tx.failure = f"write failed ({count}/{len(packet)} bytes)"
                # Never replay a partial extension. A truncated drive frame
                # must be resynchronized by a complete motion-only frame.
                return count >= len(motion)
        finally:
            self._steering_lock.release()

    def _write_current_frame(self) -> None:
        state = self._state_snapshot()
        frame = encode_pi_frame(state)
        try:
            forward = (state.drive_enabled and not state.estop and not state.brake_pct
                       and state.speed_mps > 0 and bool(frame[3] or frame[4]))
            if not (self.steering_maintenance_enabled and self._write_patrol_pair(frame, forward)):
                self._serial_write(frame)
            with self._stats_lock:
                self._stats.tx_frames_ok += 1
            if self._log_enabled:
                print(f"[TX] {frame.hex(' ')}")
        except Exception:
            with self._stats_lock:
                self._stats.tx_errors += 1

    def _send_safe_frames(self, count: int, *, preserve_estop: bool = False) -> None:
        self._set_safe_state(preserve_estop=preserve_estop)
        for _ in range(max(0, int(count))):
            try:
                self._write_current_frame()
            except Exception:
                pass
            time.sleep(self.tx_period_s)

    def steering_transaction(self, ticket: int, operation: int, payload: bytes):
        if not self.steering_maintenance_enabled or not self._running:
            raise ValueError("steering maintenance is disabled")
        now = time.monotonic()
        with self._steering_lock:
            pending = self._steering_transaction
            if ticket:
                if pending is None or pending.ticket != ticket:
                    raise ValueError("unknown transaction")
                if pending.result is not None:
                    self._steering_transaction = None
                    return ticket, pending.result
                failure = pending.failure
                if not failure and not pending.sent and now >= pending.send_by:
                    failure = "not sent before dispatch deadline"
                if not failure and now >= pending.deadline:
                    failure = "no acknowledgement before timeout"
                if failure:
                    self._steering_transaction = None
                    self._forget_steering()
                    self._ota_verified_until = 0.0
                    raise ValueError(f"steering UART ticket {ticket}: {failure}")
                return ticket, None
            if pending is not None and now < pending.deadline:
                raise ValueError("steering UART transaction already pending")
            if pending is not None:
                self._forget_steering()
            if pending is not None or operation == 11:
                self._ota_verified_until = 0.0
                self._steering_compatible = False
            if operation in OTA_OPS:
                if now >= self._ota_verified_until:
                    raise ValueError(
                        "OTA compatibility requires a recent matching firmware revision"
                    )
            elif operation not in (0, 11) and not self._steering_compatible:
                probe = operation == 5 and payload == b"NV"
                pwm = self._pwm_verified and pwm_diagnostic_request(operation, payload)
                if not self._diagnostic_revision or not (probe or pwm):
                    raise ValueError("steering firmware compatibility required: verify PWM "
                                     "diagnostics or match the configured revision for control")
            if operation in (11, STATUS) or pending is not None:
                self._observer_token = None
            if operation in (CONFIGURE, STOP) and self._observer_token is None:
                raise ValueError("read observer capability first")
            if operation == CONFIGURE and (
                len(payload) != 8 or int.from_bytes(payload[:4], "little") != self._observer_token
            ):
                raise ValueError("invalid observer session")
            if operation == CONFIGURE and payload[6] in (4, 5) and (
                self._observer_version < (4 if payload[6] == 5 else 2) or not (
                    128 <= payload[7] <= 219 or (self._observer_version >= 3 and payload[7] == 255)
                    or (payload[6] == 5 and payload[7] in (253, 254)
                        and payload[4:6] == b"\x01\x00")
                )
            ):
                raise ValueError("invalid active compensation request")
            self._steering_ticket = self._steering_ticket % 65535 + 1
            ticket = self._steering_ticket
            frame = encode_request(ticket, operation, payload)
            active = operation == CONFIGURE and payload[6] in (4, 5)
            timeout = 0.38 if active else 0.85
            self._steering_transaction = SteeringTransaction(
                ticket, operation, frame, now + timeout, now + (0.08 if active else timeout),
                patrol=active and payload[6] == 5)
            return ticket, None

    def _send_steering_request(self, next_tick: float) -> None:
        # Poll only before the first write. Keep the 8 ms motion reserve
        # and the original send deadline, even after a delayed wakeup.
        for _ in range(5):
            if not self._try_steering_write(next_tick) or self._stop_event.wait(0.002):
                return
        self._try_steering_write(next_tick)

    def _try_steering_write(self, next_tick: float) -> bool:
        """Return true only when the port was busy before any write was attempted."""
        with self._steering_lock:
            tx = self._steering_transaction
            if tx is None or tx.patrol or tx.sent or tx.failure or time.monotonic() >= tx.send_by:
                return False
            with self._serial_lock:
                port = self._serial
                try:
                    now = time.monotonic()
                    if (port is None or not port.is_open or now >= tx.send_by
                            or next_tick - now < 0.008 or self._stop_event.is_set()):
                        return False
                    if port.out_waiting:
                        return next_tick - now >= 0.010 and tx.send_by - now > 0.002
                    fd = port.fileno()
                    now = time.monotonic()
                    if now >= tx.send_by or next_tick - now < 0.008:
                        return False
                    # Keep the nonblocking descriptor. A short write may have
                    # reached the device, so never replay it or its suffix.
                    count = os.write(fd, tx.frame)
                    if count == len(tx.frame):
                        tx.sent = True
                    else:
                        tx.failure = f"write failed ({count}/{len(tx.frame)} bytes)"
                except (OSError, serial.SerialException) as exc:
                    tx.failure = f"write failed ({type(exc).__name__})"
        return False

    def _read_steering_response(self, frame: bytes) -> None:
        try:
            ticket, operation, payload = decode_response(frame)
        except ValueError:
            return
        with self._steering_lock:
            tx = self._steering_transaction
            if (tx is not None and tx.sent and not tx.failure and time.monotonic() < tx.deadline
                    and (tx.ticket, tx.operation) == (ticket, operation)):
                if operation == 11 and self.probe_path_brake:
                    # A managed OTA allowlist can include an incompatible rollback.
                    self.path_brake_compatible = payload in (b"a84e7e5b", b"b4b86cb3")
                    if tx.brake_probe:
                        self._steering_transaction = None
                        return
                tx.result = payload
                if operation == 5 and tx.frame == encode_request(ticket, 5, b"NV"):
                    # Older firmware may ignore NV and return the active profile.
                    self._pwm_verified = payload[0] == 0 and payload[7] == ord("N")
                if operation in (STATUS, CONFIGURE, STOP):
                    self._observer_token = None
                    if operation == CONFIGURE or tx.frame == encode_request(ticket, STATUS, b""):
                        try:
                            state = decode_state(payload)
                            self._observer_token = state["token"]
                            self._observer_version = state["version"]
                        except ValueError:
                            pass
                if operation == 11:
                    # download() repeats revision before reading the frozen buffer.
                    # Only retain a successful probe for the very same boot and SHA.
                    if payload != self._diagnostic_revision:
                        self._pwm_verified = False
                    self._diagnostic_revision = (
                        payload if re.fullmatch(rb"[0-9a-f]{8}", payload)
                        and payload != b"00000000" else None)
                    self._steering_compatible = payload == self.steering_firmware_revision
                    # Cover one AP exchange (5 s polling plus UART transactions).
                    # Never use the steering allowlist to authorize radio commands.
                    if payload in self.ota_revisions:
                        self._ota_verified_until = time.monotonic() + 8.0
                    else:
                        self._ota_verified_until = 0.0

    def _tx_loop(self) -> None:
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            self._write_current_frame()
            next_tick += self.tx_period_s
            if self.steering_maintenance_enabled or (
                    self.probe_path_brake and self._steering_transaction is not None):
                self._send_steering_request(next_tick)
            wait_s = max(0.0, next_tick - time.monotonic())
            self._stop_event.wait(wait_s)

    def _observe_boot(self, boot):
        # Only RX calls this method. A valid F4/F5 may arrive before F3.
        with self._history_lock:
            previous = self._diagnostic_boot
            if previous is None:
                previous = self._history.boot
            self._diagnostic_boot = boot
            rebooted = previous is not None and previous != boot
            if rebooted:
                self._history.received = None
                self._trace = TraceHistory()
                self._steering_trace = SteeringHistory()
        if rebooted:
            with self._steering_lock:
                self._ota_verified_until = 0.0
                self.path_brake_compatible = False
                self._forget_steering()
                tx = self._steering_transaction
                if tx is not None:
                    tx.result = None
                    tx.failure = "ESP32 restarted"

    def _rx_loop(self) -> None:
        maintenance = self.steering_maintenance_enabled or self.probe_path_brake
        parser = EspFrameParser(maintenance=maintenance)
        while not self._stop_event.is_set():
            with self._serial_lock:
                ser = self._serial

            if ser is None or not ser.is_open:
                self._stop_event.wait(0.02)
                continue

            try:
                # The only RX reader can drain queued bytes without waiting for
                # a full batch. On an idle line block for one byte with the
                # existing timeout. The streaming parser keeps partial frames.
                chunk = ser.read(min(128, ser.in_waiting or 1))
            except Exception:
                self._stop_event.wait(0.02)
                continue

            if not chunk:
                continue

            frames = parser.feed(chunk)
            with self._stats_lock:
                self._stats.rx_parse_drops = parser.dropped_partial_frames
                self._stats.rx_crc_errors = parser.crc_error_frames

            for frame in frames:
                if frame[0] in (TRACE_HEADER, STEERING_HEADER):
                    steering = frame[0] == STEERING_HEADER
                    decode = decode_steering if steering else decode_trace
                    try:
                        row = decode(frame, time.time())
                    except ValueError:
                        parser.crc_error_frames += 1
                        with self._stats_lock:
                            self._stats.rx_crc_errors = parser.crc_error_frames
                        continue
                    if row is not None:
                        self._observe_boot(row["boot"])
                        with self._history_lock:
                            history = self._steering_trace if steering else self._trace
                            history.receive(row, time.monotonic())
                    continue
                if frame[0] == HEALTH_HEADER:
                    try:
                        packet = decode_health(frame)
                    except ValueError:
                        parser.crc_error_frames += 1
                        continue
                    self._observe_boot(packet[0])
                    with self._history_lock:
                        self._history.receive(packet, time.monotonic(), time.time())
                    continue
                if maintenance and frame[0] == RESPONSE_HEADER:
                    self._read_steering_response(frame)
                    continue
                try:
                    frame_kind, payload = decode_transport_frame(frame)
                except ValueError:
                    with self._stats_lock:
                        self._stats.rx_crc_errors += 1
                    continue

                with self._stats_lock:
                    self._stats.rx_frames_ok += 1
                    if frame_kind == "telemetry":
                        self._stats.rx_control_frames_ok += 1
                    elif frame_kind == "battery":
                        self._stats.rx_battery_frames_ok += 1

                if frame_kind == "telemetry":
                    telemetry = payload
                    with self._telemetry_lock:
                        self._latest_telemetry = telemetry

                    if self._log_enabled:
                        speed = (
                            "N/A"
                            if telemetry.speed_mps is None
                            else f"{telemetry.speed_mps:.2f}"
                        )
                        steer = (
                            "N/A"
                            if telemetry.steer_deg is None
                            else f"{telemetry.steer_deg:.2f}"
                        )
                        print(
                            "[RX]"
                            f" src={telemetry.control_source.name}"
                            f" speed={speed}m/s"
                            f" steer={steer}deg"
                            f" brake={telemetry.brake_applied_pct}%"
                            f" flags=0x{telemetry.status_flags:02X}"
                        )
                elif frame_kind == "battery":
                    battery = payload
                    with self._battery_telemetry_lock:
                        self._latest_battery_telemetry = battery

                    if self._log_enabled:
                        print(
                            "[RX][BAT]"
                            f" voltage={battery.battery_voltage_v:.2f}V"
                            f" adc={battery.adc_pin_voltage_v:.3f}V"
                            f" age={battery.sample_age_s:.1f}s"
                            f" ready={int(battery.ready)}"
                            f" fresh={int(battery.fresh)}"
                            f" suspect={int(battery.suspect)}"
                            f" flags=0x{battery.status_flags:02X}"
                        )
