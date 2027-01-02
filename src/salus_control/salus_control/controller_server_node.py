from __future__ import annotations

import json
import math
import re
import time
from pathlib import Path
from dataclasses import asdict
from copy import deepcopy

import rclpy
from salus_interfaces.msg import (
    BatteryMissionGuard,
    CmdVelFinal,
    DriveTelemetry,
    VehicleCommand,
)
from salus_interfaces.srv import SetSimBatteryPreset, SetSimBatteryState, SteeringMaintenance
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .battery_estimator import (
    BatteryEstimator,
    battery_state_label,
    parse_soc_curve_points,
)
from .control_logic import (
    DesiredCommand,
    apply_link_loss_pause,
    command_from_cmd_vel,
    safe_command,
    select_effective_command,
)
from .canonical_command_consumer import (
    CanonicalCommandConfig,
    CanonicalCommandConsumer,
    CanonicalCommandSample,
    desired_command_from_canonical,
)
from .external_battery import external_battery_sample
from .remote_stop_rearm import RearmEvidence, SIM_STATIONARY_LIMIT_MPS, rearm_block_reason
from .remote_stop_store import RemoteStopStore
from .serial_port_resolver import resolve_serial_port
from .traction_patterns import HallPatterns
from .transport_backends import create_transport_backend


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, float(value)))


def _command_log_state(cmd: DesiredCommand) -> tuple:
    """Keep mode and limit transitions visible even without per-sample logging."""
    direction = (cmd.speed_mps > 0) - (cmd.speed_mps < 0)
    return (cmd.command_source, cmd.drive_enabled, cmd.estop, cmd.brake_pct,
            direction, cmd.speed_limited, cmd.steer_saturated)


def validate_command_input_mode(command_input_mode: str, transport_backend: str) -> str:
    """Validate exclusive command authority for this migration cut."""
    mode = str(command_input_mode).strip().lower()
    backend = str(transport_backend).strip().lower()
    if mode not in ("legacy_cmd_vel", "canonical_vehicle_command"):
        raise ValueError(
            "command_input_mode must be 'legacy_cmd_vel' or "
            "'canonical_vehicle_command'"
        )
    if mode == "canonical_vehicle_command" and backend != "sim_gazebo":
        raise ValueError(
            "canonical_vehicle_command is restricted to the sim_gazebo "
            "backend in this migration cut"
        )
    return mode


class ControllerServerNode(Node):
    def __init__(self) -> None:
        # Do not collide with Nav2's /controller_server parameter services.
        super().__init__("salus_controller")

        self.declare_parameter("serial_port", "auto")
        self.declare_parameter("serial_baud", 115200)
        self.declare_parameter("serial_tx_hz", 50.0)
        self.declare_parameter("max_speed_mps", 4.0)
        self.declare_parameter("max_reverse_mps", 1.30)
        self.declare_parameter("control_hz", 30.0)
        self.declare_parameter("telemetry_pub_hz", 10.0)
        self.declare_parameter("enable_wheel_samples", False)
        self.declare_parameter("auto_timeout_s", 0.7)
        self.declare_parameter("vx_deadband_mps", 0.10)
        self.declare_parameter("vx_min_effective_mps", 0.75)
        self.declare_parameter("wheelbase_m", 0.94)
        self.declare_parameter("steering_limit_rad", 0.5235987756)
        self.declare_parameter("operational_steering_limit_rad", 0.3141592654)
        self.declare_parameter("manual_operational_steering_limit_rad", 0.5235987756)
        self.declare_parameter("reverse_brake_pct", 20)
        self.declare_parameter("invert_steer_from_cmd_vel", False)
        self.declare_parameter("auto_drive_enabled", True)
        self.declare_parameter("estop_brake_pct", 100)
        self.declare_parameter("telemetry_stale_timeout_s", 0.5)
        self.declare_parameter("battery_source", "transport")
        self.declare_parameter("battery_backend_state_topic", "/battery/backend_state")
        self.declare_parameter("battery_state_topic", "/battery_state")
        self.declare_parameter("battery_guard_topic", "/battery_mission_guard")
        self.declare_parameter("battery_full_voltage", 53.5)
        self.declare_parameter("battery_empty_voltage", 44.5)
        self.declare_parameter("battery_low_voltage", 47.0)
        self.declare_parameter("battery_critical_voltage", 45.0)
        self.declare_parameter("battery_telemetry_stale_timeout_s", 3.0)
        self.declare_parameter(
            "battery_soc_curve_points",
            [
                44.5,
                0.0,
                46.5,
                0.15,
                48.0,
                0.35,
                50.0,
                0.60,
                52.0,
                0.85,
                53.5,
                1.0,
            ],
        )
        self.declare_parameter("battery_return_home_voltage", 46.5)
        self.declare_parameter("battery_return_home_persist_s", 30.0)
        self.declare_parameter("battery_guard_clear_voltage", 48.0)
        self.declare_parameter("battery_guard_clear_persist_s", 30.0)
        self.declare_parameter("transport_backend", "uart")
        self.declare_parameter("remote_stop_state_file", "")
        self.declare_parameter("enable_uart_remote_stop", False)
        self.declare_parameter("experimental_path_brake", False)
        self.declare_parameter("enable_remote_link_motion_hold", False)
        self.declare_parameter("command_input_mode", "legacy_cmd_vel")
        self.declare_parameter("canonical_command_topic", "/vehicle/command_shadow")
        self.declare_parameter("canonical_max_future_skew_s", 0.1)
        self.declare_parameter("sim_cmd_vel_topic", "/cmd_vel_gazebo")
        self.declare_parameter("sim_odom_topic", "/odom_raw")
        self.declare_parameter("sim_joint_states_topic", "/joint_states")
        self.declare_parameter("sim_front_left_steer_joint", "front_left_steer_joint")
        self.declare_parameter("sim_front_right_steer_joint", "front_right_steer_joint")
        self.declare_parameter("sim_wheelbase_m", 0.94)
        self.declare_parameter("sim_track_width_m", 0.75)
        self.declare_parameter("sim_max_steering_angle_rad", 0.5235987756)
        self.declare_parameter("sim_telemetry_timeout_s", 0.5)
        self.declare_parameter("sim_invert_actuation_steer_sign", False)
        self.declare_parameter("sim_invert_measured_steer_sign", True)
        self.declare_parameter("sim_max_joint_odom_steer_delta_deg", 5.0)

        requested_serial_port = self.get_parameter("serial_port").value
        serial_selection = resolve_serial_port(requested_serial_port)
        self._serial_port = serial_selection.port
        self._serial_baud = int(self.get_parameter("serial_baud").value)
        self._serial_tx_hz = float(self.get_parameter("serial_tx_hz").value)
        self._max_speed_mps = float(self.get_parameter("max_speed_mps").value)
        self._max_reverse_mps = float(self.get_parameter("max_reverse_mps").value)
        if self._max_reverse_mps < 0.0:
            self.get_logger().warn(
                f"Invalid max_reverse_mps={self._max_reverse_mps:.3f}; clamping to 0.0"
            )
            self._max_reverse_mps = 0.0
        self._control_hz = max(1.0, float(self.get_parameter("control_hz").value))
        self._telemetry_pub_hz = max(1.0, float(self.get_parameter("telemetry_pub_hz").value))
        self._auto_timeout_s = float(self.get_parameter("auto_timeout_s").value)
        self._vx_deadband_mps = float(self.get_parameter("vx_deadband_mps").value)
        if self._vx_deadband_mps < 0.0:
            self.get_logger().warn(
                f"Invalid vx_deadband_mps={self._vx_deadband_mps:.3f}; clamping to 0.0"
            )
            self._vx_deadband_mps = 0.0
        self._vx_min_effective_mps = float(self.get_parameter("vx_min_effective_mps").value)
        if self._vx_min_effective_mps < 0.0:
            self.get_logger().warn(
                f"Invalid vx_min_effective_mps={self._vx_min_effective_mps:.3f}; clamping to 0.0"
            )
            self._vx_min_effective_mps = 0.0
        if self._vx_min_effective_mps > self._max_speed_mps:
            self.get_logger().warn(
                "vx_min_effective_mps greater than max_speed_mps; "
                f"using max_speed_mps={self._max_speed_mps:.3f} as effective minimum"
            )
            self._vx_min_effective_mps = self._max_speed_mps
        self._wheelbase_m = max(1.0e-6, float(self.get_parameter("wheelbase_m").value))
        self._steering_limit_rad = abs(
            float(self.get_parameter("steering_limit_rad").value)
        )
        if self._steering_limit_rad < 1.0e-6:
            self.get_logger().warn(
                "Invalid steering_limit_rad; using default 0.5235987756 rad"
            )
            self._steering_limit_rad = 0.5235987756
        self._operational_steering_limit_rad = abs(
            float(self.get_parameter("operational_steering_limit_rad").value)
        )
        if self._operational_steering_limit_rad < 1.0e-6:
            self.get_logger().warn(
                "Invalid operational_steering_limit_rad; using steering_limit_rad"
            )
            self._operational_steering_limit_rad = self._steering_limit_rad
        self._effective_steering_limit_rad = min(
            self._steering_limit_rad,
            self._operational_steering_limit_rad,
        )
        self._manual_operational_steering_limit_rad = abs(
            float(self.get_parameter("manual_operational_steering_limit_rad").value)
        )
        if self._manual_operational_steering_limit_rad < 1.0e-6:
            self.get_logger().warn(
                "Invalid manual_operational_steering_limit_rad; using steering_limit_rad"
            )
            self._manual_operational_steering_limit_rad = self._steering_limit_rad
        self._manual_effective_steering_limit_rad = min(
            self._steering_limit_rad,
            self._manual_operational_steering_limit_rad,
        )
        self._reverse_brake_pct = int(self.get_parameter("reverse_brake_pct").value)
        self._invert_steer_from_cmd_vel = bool(
            self.get_parameter("invert_steer_from_cmd_vel").value
        )
        self._auto_drive_enabled = bool(self.get_parameter("auto_drive_enabled").value)
        self._estop_brake_pct = int(self.get_parameter("estop_brake_pct").value)
        self._telemetry_stale_timeout_s = max(
            0.05, float(self.get_parameter("telemetry_stale_timeout_s").value)
        )
        self._battery_source = str(self.get_parameter("battery_source").value)
        if self._battery_source not in ("transport", "external"):
            raise ValueError("battery_source must be transport or external")
        self._external_battery = None
        self._external_battery_subscription = None
        if self._battery_source == "external":
            self._external_battery_subscription = self.create_subscription(
                BatteryState, str(self.get_parameter("battery_backend_state_topic").value),
                self._on_external_battery, 10)
        self._battery_state_topic = str(self.get_parameter("battery_state_topic").value)
        self._battery_guard_topic = str(self.get_parameter("battery_guard_topic").value)
        self._battery_full_voltage = float(self.get_parameter("battery_full_voltage").value)
        self._battery_empty_voltage = float(self.get_parameter("battery_empty_voltage").value)
        self._battery_low_voltage = float(self.get_parameter("battery_low_voltage").value)
        self._battery_critical_voltage = float(
            self.get_parameter("battery_critical_voltage").value
        )
        self._battery_telemetry_stale_timeout_s = max(
            0.5, float(self.get_parameter("battery_telemetry_stale_timeout_s").value)
        )
        battery_soc_curve_values = self.get_parameter("battery_soc_curve_points").value
        try:
            battery_soc_curve_points = parse_soc_curve_points(battery_soc_curve_values)
        except ValueError as exc:
            self.get_logger().warn(
                f"Invalid battery_soc_curve_points; using defaults ({exc})"
            )
            battery_soc_curve_points = parse_soc_curve_points(None)
        if self._battery_full_voltage <= self._battery_empty_voltage:
            self.get_logger().warn(
                "battery_full_voltage must be greater than battery_empty_voltage; "
                "adjusting to keep a valid range"
            )
            self._battery_full_voltage = self._battery_empty_voltage + 1.0
        self._battery_estimator = BatteryEstimator(
            soc_curve_points=battery_soc_curve_points,
            return_home_voltage_v=float(
                self.get_parameter("battery_return_home_voltage").value
            ),
            return_home_persist_s=float(
                self.get_parameter("battery_return_home_persist_s").value
            ),
            guard_clear_voltage_v=float(
                self.get_parameter("battery_guard_clear_voltage").value
            ),
            guard_clear_persist_s=float(
                self.get_parameter("battery_guard_clear_persist_s").value
            ),
        )
        self._transport_backend = str(self.get_parameter("transport_backend").value)
        self._command_input_mode = validate_command_input_mode(
            self.get_parameter("command_input_mode").value,
            self._transport_backend,
        )
        self._canonical_command_topic = str(
            self.get_parameter("canonical_command_topic").value
        )
        self._sim_cmd_vel_topic = str(self.get_parameter("sim_cmd_vel_topic").value)
        self._sim_odom_topic = str(self.get_parameter("sim_odom_topic").value)
        self._sim_joint_states_topic = str(
            self.get_parameter("sim_joint_states_topic").value
        )
        self._sim_front_left_steer_joint = str(
            self.get_parameter("sim_front_left_steer_joint").value
        )
        self._sim_front_right_steer_joint = str(
            self.get_parameter("sim_front_right_steer_joint").value
        )
        self._sim_wheelbase_m = max(1.0e-6, float(self.get_parameter("sim_wheelbase_m").value))
        self._sim_track_width_m = max(
            0.0, float(self.get_parameter("sim_track_width_m").value)
        )
        self._sim_max_steering_angle_rad = abs(
            float(self.get_parameter("sim_max_steering_angle_rad").value)
        )
        self._sim_telemetry_timeout_s = max(
            0.05, float(self.get_parameter("sim_telemetry_timeout_s").value)
        )
        self._sim_invert_actuation_steer_sign = bool(
            self.get_parameter("sim_invert_actuation_steer_sign").value
        )
        self._sim_invert_measured_steer_sign = bool(
            self.get_parameter("sim_invert_measured_steer_sign").value
        )
        self._sim_max_joint_odom_steer_delta_deg = max(
            0.0, float(self.get_parameter("sim_max_joint_odom_steer_delta_deg").value)
        )

        self._auto_cmd = safe_command()
        self._auto_stamp_s = 0.0
        self._last_source = "init"
        self._last_steer_saturated = False
        self._canonical_consumer = None
        if self._command_input_mode == "canonical_vehicle_command":
            self._canonical_consumer = CanonicalCommandConsumer(
                CanonicalCommandConfig(
                    max_forward_speed_mps=self._max_speed_mps,
                    max_reverse_speed_mps=self._max_reverse_mps,
                    max_steering_angle_rad=self._sim_max_steering_angle_rad,
                    max_valid_for_s=self._auto_timeout_s,
                    max_future_skew_s=float(
                        self.get_parameter("canonical_max_future_skew_s").value
                    ),
                )
            )

        self._allow_friction = self.declare_parameter(
            "allow_steering_friction_trial", False).value
        self.declare_parameter("steering_maintenance_enabled", False)
        self.declare_parameter("steering_firmware_revision", "")
        self.declare_parameter("ota_firmware_revision", "")
        self._client = create_transport_backend(
            node=self,
            transport_backend=self._transport_backend,
            serial_port=self._serial_port,
            serial_baud=self._serial_baud,
            serial_tx_hz=self._serial_tx_hz,
            max_speed_mps=self._max_speed_mps,
            max_reverse_mps=self._max_reverse_mps,
            sim_cmd_vel_topic=self._sim_cmd_vel_topic,
            sim_odom_topic=self._sim_odom_topic,
            sim_joint_states_topic=self._sim_joint_states_topic,
            sim_front_left_steer_joint=self._sim_front_left_steer_joint,
            sim_front_right_steer_joint=self._sim_front_right_steer_joint,
            sim_wheelbase_m=self._sim_wheelbase_m,
            sim_track_width_m=self._sim_track_width_m,
            sim_max_steering_angle_rad=self._sim_max_steering_angle_rad,
            sim_telemetry_timeout_s=self._sim_telemetry_timeout_s,
            sim_invert_actuation_steer_sign=self._sim_invert_actuation_steer_sign,
            sim_invert_measured_steer_sign=self._sim_invert_measured_steer_sign,
            sim_max_joint_odom_steer_delta_deg=self._sim_max_joint_odom_steer_delta_deg,
        )
        self._service_brake_sent_at = None
        self._path_brake_ns = 0
        self._path_brake_enabled = (
            self._transport_backend == "uart"
            and self._command_input_mode == "legacy_cmd_vel"
            and bool(self.get_parameter("experimental_path_brake").value)
        )
        self._remote_stop_active = False
        uart_remote_stop = self._transport_backend == "uart" and bool(
            self.get_parameter("enable_uart_remote_stop").value
        )
        remote_stop_enabled = self._transport_backend == "sim_gazebo" or uart_remote_stop
        stop_state_file = str(self.get_parameter("remote_stop_state_file").value)
        if uart_remote_stop and not stop_state_file:
            raise ValueError("UART remote stop requires a persistent state file")
        self._remote_stop_store = RemoteStopStore(stop_state_file if remote_stop_enabled else "")
        try:
            self._remote_stop_active = self._remote_stop_store.load()
        except OSError as error:
            self._remote_stop_active = True
            self.get_logger().error(f"Remote stop state unreadable: {error}")
        if self._remote_stop_active:
            self._apply_to_controller(self._remote_stop_command())
        if bool(self.get_parameter("steering_maintenance_enabled").value):
            if not hasattr(self._client, "enable_steering_maintenance"):
                raise ValueError("steering maintenance requires the real UART backend")
            revision = str(self.get_parameter("steering_firmware_revision").value)
            if not re.fullmatch("[0-9a-f]{8}", revision):
                raise ValueError(
                    "steering maintenance requires the expected eight-digit firmware SHA"
                )
            ota_revision = str(self.get_parameter("ota_firmware_revision").value)
            if ota_revision == "managed":
                if not uart_remote_stop:
                    raise ValueError("managed OTA requires persistent UART stop")
                ota_revision = Path(stop_state_file).with_name("ota-revisions")
            elif ota_revision and not re.fullmatch("[0-9a-f]{8}", ota_revision):
                raise ValueError("OTA maintenance requires the expected eight-digit firmware SHA")
            self._client.enable_steering_maintenance(revision, ota_revision)
            self._steering_maintenance_service = self.create_service(
                SteeringMaintenance, "/controller/steering_maintenance",
                self._steering_maintenance_request,
            )
        self._history_service = self.create_service(
            Trigger, "/controller/sensor_history", self._get_sensor_history)
        self._client.start()

        self.get_logger().info(
            "controller serial port selected "
            f"(reason={serial_selection.reason}, requested={requested_serial_port}, "
            f"resolved={self._serial_port})"
        )

        if self._command_input_mode == "legacy_cmd_vel":
            self.create_subscription(
                CmdVelFinal, "/cmd_vel_final", self._on_cmd_vel_final, 10
            )
            command_source_topic = "/cmd_vel_final"
        else:
            self.create_subscription(
                VehicleCommand,
                self._canonical_command_topic,
                self._on_canonical_vehicle_command,
                10,
            )
            command_source_topic = self._canonical_command_topic
        self._status_pub = self.create_publisher(String, "/controller/status", 10)
        self._hall_patterns = HallPatterns()
        self._last_patterns = time.monotonic()
        self._telemetry_pub = self.create_publisher(String, "/controller/telemetry", 10)
        self._drive_telemetry_pub = self.create_publisher(
            DriveTelemetry, "/controller/drive_telemetry", 10
        )
        self._wheel_pub = None
        if (self._transport_backend in ("uart", "sim_gazebo")
                and self.get_parameter("enable_wheel_samples").value):
            self._wheel_pub = self.create_publisher(
                DriveTelemetry, "/controller/wheel_samples", 1
            )
            self._last_wheel_rx = None
            self.create_timer(0.05, self._wheel_tick)
        self._battery_state_pub = self.create_publisher(
            BatteryState, self._battery_state_topic, 10
        )
        self._battery_guard_pub = self.create_publisher(
            BatteryMissionGuard, self._battery_guard_topic, 10
        )
        self._sim_battery_preset_srv = None
        self._sim_battery_state_srv = None
        if hasattr(self._client, "set_sim_battery_preset") and hasattr(
            self._client, "set_sim_battery_state"
        ):
            self._sim_battery_preset_srv = self.create_service(
                SetSimBatteryPreset,
                "/sim_battery/set_preset",
                self._on_set_sim_battery_preset,
            )
            self._sim_battery_state_srv = self.create_service(
                SetSimBatteryState,
                "/sim_battery/set_state",
                self._on_set_sim_battery_state,
            )

        if remote_stop_enabled:
            self.create_service(Trigger, "~/activate_remote_stop", self._activate_remote_stop)
            self.create_service(Trigger, "~/rearm_remote_stop", self._rearm_remote_stop)
            self.create_service(Trigger, "~/get_remote_stop", self._get_remote_stop)
            if self._remote_stop_active:
                self._control_tick()

        self._remote_link_motion_hold = False
        if self.get_parameter("enable_remote_link_motion_hold").value:
            self.create_subscription(
                Bool, "/salus/remote_link_pause_due", self._on_remote_link_pause,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )

        self.create_timer(1.0 / self._control_hz, self._control_tick)
        self.create_timer(1.0 / self._telemetry_pub_hz, self._telemetry_tick)

        self.get_logger().info(
            "controller_server ready "
            f"(backend={self._transport_backend}, serial={self._serial_port}@{self._serial_baud}, "
            f"input={self._command_input_mode}, source={command_source_topic})"
        )
        if self._sim_battery_preset_srv is not None:
            self.get_logger().info(
                "sim battery services ready "
                "(/sim_battery/set_preset, /sim_battery/set_state)"
            )

        self._patrol = None
        if self._allow_friction and hasattr(self, "_steering_maintenance_service"):
            from .local_patrol import ControllerPatrol
            try:
                self._patrol = ControllerPatrol(self)
            except OSError as exc:
                self.get_logger().error(f"Local patrol unavailable: {exc}")

    @staticmethod
    def _abs_float(value: object) -> float:
        try:
            return abs(float(value))
        except (TypeError, ValueError):
            return 0.0

    def _battery_traction_active(self, telemetry, command_state: dict) -> bool:
        drive_enabled = bool(command_state.get("drive_enabled", False))
        brake_applied_pct = (
            int(telemetry.brake_applied_pct)
            if telemetry is not None and getattr(telemetry, "brake_applied_pct", None) is not None
            else int(command_state.get("brake_pct", 0) or 0)
        )
        requested_speed_abs = self._abs_float(command_state.get("speed_mps", 0.0))
        measured_speed_abs = (
            self._abs_float(telemetry.speed_mps)
            if telemetry is not None and telemetry.speed_mps is not None
            else 0.0
        )
        return bool(
            drive_enabled
            and brake_applied_pct < 5
            and requested_speed_abs > 0.35
            and requested_speed_abs > (measured_speed_abs + 0.15)
        )

    def _steering_maintenance_request(self, request, response):
        from .rpy_esp32_comms.steering_wire import OTA_OPEN

        try:
            patrol = getattr(self, "_patrol", None)
            if patrol and patrol.busy():
                if request.operation == 15:
                    patrol.cancel.set()
                raise ValueError("steering UART transaction already pending")
            if request.operation == OTA_OPEN and not self._remote_stop_active:
                raise ValueError("OTA requires maintained remote stop")
            if (request.operation == 14 and len(request.payload) >= 7
                    and request.payload[6] in (4, 5) and not self._allow_friction):
                raise ValueError("active friction trial disabled at controller startup")
            ticket, payload = self._client.steering_transaction(
                request.ticket, request.operation, bytes(request.payload)
            )
            response.ok = True
            response.ticket = ticket
            response.pending = payload is None
            if payload is not None:
                response.payload = list(payload)
        except ValueError as exc:
            response.error = str(exc)
        return response

    def _service_brake_confirmed(self, now: float) -> bool:
        sent = self._service_brake_sent_at
        if (sent is None or self._remote_link_motion_hold
                or not self._client.service_brake_compatible):
            return False
        t = self._client.get_latest_telemetry()
        return bool(
            t is not None and sent < t.rx_monotonic_s <= now
            and now - t.rx_monotonic_s <= self._telemetry_stale_timeout_s
            and t.ready and t.pi_fresh and not t.failsafe_active
            and not t.estop_active and not t.overspeed_active
            and t.control_source.name == "NONE" and t.brake_applied_pct == 100
            and t.speed_mps is not None and math.isfinite(t.speed_mps)
        )

    def _on_cmd_vel_final(self, msg: CmdVelFinal) -> None:
        if self._remote_stop_active:
            return
        command_source = int(getattr(msg, "source", int(CmdVelFinal.SOURCE_UNKNOWN)))
        cmd = command_from_cmd_vel(
            linear_x=msg.twist.linear.x,
            angular_z=msg.twist.angular.z,
            brake_pct=msg.brake_pct,
            max_speed_mps=self._max_speed_mps,
            max_reverse_mps=self._max_reverse_mps,
            vx_deadband_mps=self._vx_deadband_mps,
            vx_min_effective_mps=self._vx_min_effective_mps,
            wheelbase_m=self._wheelbase_m,
            steering_limit_rad=self._steering_limit_rad,
            invert_steer=self._invert_steer_from_cmd_vel,
            auto_drive_enabled=self._auto_drive_enabled,
            reverse_brake_pct=self._reverse_brake_pct,
            operational_steering_limit_rad=self._operational_steering_limit_rad,
            manual_operational_steering_limit_rad=self._manual_operational_steering_limit_rad,
            command_source=command_source,
        )
        previous, previous_stamp = self._auto_cmd, self._auto_stamp_s
        now = time.monotonic()
        manual_hold = (previous.service_brake
                       and previous.command_source == CmdVelFinal.SOURCE_MANUAL)
        if command_source == CmdVelFinal.SOURCE_PATH_BRAKE:
            # An unknown, disabled or malformed request must fail closed.
            if (getattr(self, "_path_brake_enabled", False)
                    and self._client.service_brake_compatible
                    and not manual_hold
                    and msg.brake_pct == 100 and msg.twist == Twist()
                    and not self._remote_link_motion_hold):
                self._path_brake_ns = msg.path_brake_ns
                self._resume_after_ns = time.time_ns()
                cmd = DesiredCommand(brake_pct=100, command_source=command_source)
            else:
                cmd = ControllerServerNode._remote_stop_command()
        elif previous.command_source == CmdVelFinal.SOURCE_PATH_BRAKE and not cmd.estop:
            # Never insert a neutral or cache a move for later replay. Only
            # a new automatic command after feedback can end this hold.
            now_ns = time.time_ns()
            if (command_source != CmdVelFinal.SOURCE_AUTO or not cmd.drive_enabled
                    or msg.path_brake_ns != self._path_brake_ns
                    or not 0 < msg.path_brake_ns <= self._resume_after_ns
                    or not self._resume_after_ns < msg.safe_source_ns <= now_ns
                    or now_ns - msg.safe_source_ns > 250_000_000
                    or not math.isfinite(msg.twist.linear.x)
                    or not math.isfinite(msg.twist.angular.z)
                    or cmd.speed_mps <= 0
                    or not 0 <= now - previous_stamp <= self._auto_timeout_s):
                return
            # Consume the sample even if feedback is still missing. A second
            # delivery of this same sample can never become a new command.
            self._resume_after_ns = msg.safe_source_ns
            if not self._service_brake_confirmed(now):
                return
        elif manual_hold and not cmd.estop:
            # The path case above has its own recovery protocol. Only a new
            # idle manual sample can release the manual brake. A held throttle
            # keeps braking without queuing motion or expiring a live command.
            if (command_source != CmdVelFinal.SOURCE_MANUAL
                    or not 0 <= now - previous_stamp <= self._auto_timeout_s
                    or not self._service_brake_confirmed(now)):
                return
            if msg.twist != Twist():
                cmd = previous
        elif (command_source == CmdVelFinal.SOURCE_MANUAL and msg.brake_pct == 100
              and msg.twist == Twist() and not self._remote_link_motion_hold
              and not previous.estop and previous.command_source != CmdVelFinal.SOURCE_PATH_BRAKE
              and getattr(self._client, "service_brake_compatible", False)):
            cmd = DesiredCommand(brake_pct=100, command_source=command_source)
        if not cmd.service_brake or previous.command_source != cmd.command_source:
            self._service_brake_sent_at = None
        self._auto_cmd = cmd
        self._auto_stamp_s = now
        if cmd.steer_saturated and (not self._last_steer_saturated):
            self.get_logger().warning(
                "Ackermann steer saturated "
                f"(linear_x={cmd.requested_linear_x_mps:.3f} m/s, "
                f"angular_z={cmd.requested_angular_z_rps:.3f} rad/s, "
                f"requested_curvature={cmd.requested_curvature_inv_m:.3f} 1/m, "
                f"requested_steer={math.degrees(cmd.requested_steer_rad):.2f} deg, "
                f"limit={math.degrees(cmd.steering_limit_used_rad):.2f} deg)"
            )
        elif (not cmd.steer_saturated) and self._last_steer_saturated:
            self.get_logger().info("Ackermann steer saturation cleared")
        self._last_steer_saturated = bool(cmd.steer_saturated)
        resumed = self._auto_stamp_s - previous_stamp > max(0.0, self._auto_timeout_s)
        transition = resumed or _command_log_state(cmd) != _command_log_state(previous)
        logger = self.get_logger()
        if not transition and not logger.is_enabled_for(LoggingSeverity.DEBUG):
            return
        detail = (
            "cmd_vel_final rx "
            f"linear_x={msg.twist.linear.x:.3f} angular_z={msg.twist.angular.z:.3f} "
            f"brake_pct={int(msg.brake_pct)} source={command_source} -> "
            f"drive={int(cmd.drive_enabled)} estop={int(cmd.estop)} "
            f"speed_mps={cmd.speed_mps:.3f} steer_pct={cmd.steer_pct} "
            f"steer_deg={math.degrees(cmd.applied_steer_rad):.2f} "
            f"curvature={cmd.applied_curvature_inv_m:.3f} brake_pct={cmd.brake_pct}"
        )
        if transition:
            logger.info(detail)
        else:
            logger.debug(detail)

    def _on_canonical_vehicle_command(self, msg: VehicleCommand) -> None:
        if self._remote_stop_active:
            return
        assert self._canonical_consumer is not None
        sample = CanonicalCommandSample(
            stamp_ns=msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
            source=int(msg.source),
            drive_enabled=bool(msg.drive_enabled),
            emergency_stop=bool(msg.emergency_stop),
            brake_ratio=float(msg.brake_ratio),
            speed_mps=float(msg.drive.speed),
            steering_angle_rad=float(msg.drive.steering_angle),
            steering_angle_velocity_rad_s=float(msg.drive.steering_angle_velocity),
            acceleration_mps2=float(msg.drive.acceleration),
            jerk_mps3=float(msg.drive.jerk),
            valid_for_s=msg.valid_for.sec + msg.valid_for.nanosec / 1_000_000_000.0,
        )
        effective = self._canonical_consumer.ingest(
            sample,
            ros_now_ns=self.get_clock().now().nanoseconds,
            monotonic_now_s=time.monotonic(),
        )
        self._auto_cmd = desired_command_from_canonical(
            effective,
            steering_limit_rad=self._sim_max_steering_angle_rad,
        )
        self._auto_stamp_s = time.monotonic()
        self._last_source = f"canonical_{effective.reason}"

    def _on_set_sim_battery_preset(
        self,
        request: SetSimBatteryPreset.Request,
        response: SetSimBatteryPreset.Response,
    ) -> SetSimBatteryPreset.Response:
        try:
            preset = self._client.set_sim_battery_preset(str(request.preset))
        except Exception as exc:
            response.ok = False
            response.error = str(exc)
            return response

        response.ok = True
        response.error = ""
        response.applied_preset = str(preset.name)
        response.recovered_voltage_v = float(preset.recovered_voltage_v)
        response.loaded_voltage_v = float(preset.loaded_voltage_v)
        response.traction_active = bool(preset.traction_active)
        response.ready = bool(preset.ready)
        response.fresh = bool(preset.fresh)
        response.suspect = bool(preset.suspect)
        self.get_logger().info(
            "sim battery preset applied "
            f"(preset={preset.name}, recovered={preset.recovered_voltage_v:.2f}V, "
            f"loaded={preset.loaded_voltage_v:.2f}V, traction={int(preset.traction_active)}, "
            f"ready={int(preset.ready)}, fresh={int(preset.fresh)}, suspect={int(preset.suspect)})"
        )
        return response

    def _on_set_sim_battery_state(
        self,
        request: SetSimBatteryState.Request,
        response: SetSimBatteryState.Response,
    ) -> SetSimBatteryState.Response:
        try:
            state = self._client.set_sim_battery_state(
                recovered_voltage_v=float(request.recovered_voltage_v),
                loaded_voltage_v=float(request.loaded_voltage_v),
                traction_active_override=bool(request.traction_active),
                ready=bool(request.ready),
                fresh=bool(request.fresh),
                suspect=bool(request.suspect),
            )
        except Exception as exc:
            response.ok = False
            response.error = str(exc)
            return response

        response.ok = True
        response.error = ""
        response.recovered_voltage_v = float(state.recovered_voltage_v)
        response.loaded_voltage_v = float(state.loaded_voltage_v)
        response.traction_active = bool(state.traction_active_override)
        self.get_logger().info(
            "sim battery state applied "
            f"(recovered={state.recovered_voltage_v:.2f}V, "
            f"loaded={state.loaded_voltage_v:.2f}V, "
            f"traction={int(bool(state.traction_active_override))}, "
            f"ready={int(state.ready)}, fresh={int(state.fresh)}, suspect={int(state.suspect)})"
        )
        return response

    def _apply_to_controller(self, cmd: DesiredCommand) -> None:
        self._client.apply_command(cmd)

    def _activate_remote_stop(
        self, _request: Trigger.Request, response: Trigger.Response,
    ) -> Trigger.Response:
        self._remote_stop_active = True
        self._service_brake_sent_at = None
        if getattr(self, "_patrol", None):
            self._patrol.cancel.set()
        self._control_tick()
        try:
            self._remote_stop_store.save(True)
        except OSError as error:
            self.get_logger().error(f"Remote stop latched but persistence failed: {error}")
            response.message = "REMOTE_STOP_PERSISTENCE_FAILED"
            return response
        response.success = True
        response.message = "Remote stop requested at controller"
        return response

    def _get_remote_stop(
        self, _request: Trigger.Request, response: Trigger.Response,
    ) -> Trigger.Response:
        response.success = self._remote_stop_active
        return response

    def _rearm_remote_stop(
        self, _request: Trigger.Request, response: Trigger.Response,
    ) -> Trigger.Response:
        telemetry = self._client.get_latest_telemetry()
        fresh = telemetry is not None and telemetry.ready and (
            0.0 <= time.monotonic() - telemetry.rx_monotonic_s <= self._telemetry_stale_timeout_s
        )
        reason = rearm_block_reason(RearmEvidence(
            stop_active=self._remote_stop_active,
            telemetry_fresh=bool(fresh and telemetry.estop_active),
            measured_speed_mps=telemetry.speed_mps if fresh else None,
            # The web coordinator checks these before calling this private service.
            navigation_idle=True,
            manual_neutral=True,
        ), stationary_limit_mps=SIM_STATIONARY_LIMIT_MPS)
        if reason is not None:
            response.message = reason
            return response

        try:
            self._remote_stop_store.save(False)
        except OSError as error:
            self.get_logger().error(f"Remote stop release persistence failed: {error}")
            response.message = "REMOTE_STOP_PERSISTENCE_FAILED"
            return response

        self._auto_cmd = safe_command()
        self._auto_stamp_s = float("-inf")
        if self._canonical_consumer is not None:
            self._canonical_consumer.clear()
        self._remote_stop_active = False
        self._apply_to_controller(self._auto_cmd)
        response.success = True
        return response

    def _on_remote_link_pause(self, message: Bool) -> None:
        if message.data and not self._remote_link_motion_hold:
            self._remote_link_motion_hold = True
            self._control_tick()

    @staticmethod
    def _remote_stop_command() -> DesiredCommand:
        return DesiredCommand(
            drive_enabled=False, estop=True, speed_mps=0.0, steer_pct=0, brake_pct=100,
        )

    def _control_tick(self) -> None:
        if self._remote_stop_active:
            command = ControllerServerNode._remote_stop_command()
            self._apply_to_controller(command)
            self._last_source = "remote_stop"
            message = String()
            message.data = json.dumps({
                "mode": "auto",
                "input_mode": self._command_input_mode,
                "source": self._last_source,
                "fresh": False,
                "global_estop": True,
                "command": asdict(command),
                "timestamp": time.time(),
            })
            self._status_pub.publish(message)
            return

        now = time.monotonic()
        if self._canonical_consumer is not None:
            effective = self._canonical_consumer.tick(now)
            cmd = desired_command_from_canonical(
                effective,
                steering_limit_rad=self._sim_max_steering_angle_rad,
            )
            self._auto_cmd = cmd
            cmd = apply_link_loss_pause(cmd, paused=self._remote_link_motion_hold)
            source = f"canonical_{effective.reason}"
            fresh = effective.valid
            self._apply_to_controller(cmd)
            self._last_source = source
            status = {
                "mode": "auto",
                "input_mode": self._command_input_mode,
                "source": source,
                "fresh": fresh,
                "global_estop": bool(cmd.estop),
                "command": asdict(cmd),
                "timestamp": time.time(),
            }
            msg = String()
            msg.data = json.dumps(status, ensure_ascii=True)
            self._status_pub.publish(msg)
            return
        auto_cmd = self._auto_cmd
        auto_stamp_s = self._auto_stamp_s

        result = select_effective_command(
            now_s=now,
            auto_cmd=auto_cmd,
            auto_stamp_s=auto_stamp_s,
            auto_timeout_s=self._auto_timeout_s,
        )
        cmd = apply_link_loss_pause(result.command, paused=self._remote_link_motion_hold)

        if (auto_cmd.service_brake
                and (not result.fresh or self._remote_link_motion_hold
                     or not self._client.service_brake_compatible)):
            cmd = ControllerServerNode._remote_stop_command()
        if cmd.estop:
            cmd = DesiredCommand(
                drive_enabled=False,
                estop=True,
                speed_mps=0.0,
                steer_pct=0,
                brake_pct=max(cmd.brake_pct, self._estop_brake_pct),
            )
            source = "estop"
        else:
            source = result.source

        self._apply_to_controller(cmd)
        if cmd.service_brake and self._service_brake_sent_at is None:
            self._service_brake_sent_at = time.monotonic()
        self._last_source = source

        compatible = getattr(self._client, "service_brake_compatible", False)
        status = {
            "mode": "auto",
            "manual_service_brake_available": compatible,
            "path_brake_available": bool(getattr(self, "_path_brake_enabled", False)
                                         and compatible),
            "source": source,
            "fresh": result.fresh,
            "global_estop": False,
            "command": asdict(cmd),
            "timestamp": time.time(),
        }
        msg = String()
        msg.data = json.dumps(status, ensure_ascii=True)
        self._status_pub.publish(msg)

    def _on_external_battery(self, msg) -> None:
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        age_s = self.get_clock().now().nanoseconds / 1e9 - stamp_s
        if not 0 <= age_s <= self._battery_telemetry_stale_timeout_s:
            return
        if self._external_battery is not None:
            previous = self._external_battery.message.header.stamp
            if (msg.header.stamp.sec, msg.header.stamp.nanosec) <= (
                    previous.sec, previous.nanosec):
                return
        if self._external_battery is not None:
            if (time.monotonic() - self._external_battery.rx_monotonic_s
                    > self._battery_telemetry_stale_timeout_s):
                self._battery_estimator.break_continuity()
        try:
            self._external_battery = external_battery_sample(
                msg, time.monotonic() - age_s)
        except ValueError:
            self._battery_estimator.break_continuity()
            self._external_battery = None

    def _get_sensor_history(self, _request, response):
        reader = getattr(self._client, "sensor_history", None)
        record = reader(True) if reader else {"fresh": False, "active": None, "events": []}
        response.success = record["fresh"] or bool(record["events"])
        response.message = json.dumps(record, separators=(",", ":"))
        return response

    def _telemetry_tick(self) -> None:
        telemetry = self._client.get_latest_telemetry()
        battery_telemetry = (
            self._external_battery if self._battery_source == "external"
            else self._client.get_latest_battery_telemetry())
        stats = self._client.get_stats()
        command_state = self._client.get_command_state()
        battery_payload = None
        battery_msg = None
        battery_guard_msg = None
        if battery_telemetry is not None:
            battery_link_age_s = max(
                0.0, time.monotonic() - float(battery_telemetry.rx_monotonic_s)
            )
            battery_link_fresh = (
                battery_link_age_s <= self._battery_telemetry_stale_timeout_s
            )
            traction_active = self._battery_traction_active(telemetry, command_state)
            battery_estimate = self._battery_estimator.update(
                battery_telemetry.battery_voltage_v,
                sample_time_s=float(battery_telemetry.rx_monotonic_s),
                traction_active=traction_active,
                sample_valid=(self._battery_source != "external" or (
                    battery_link_fresh and not battery_telemetry.suspect)),
            )
            battery_percentage = (
                battery_telemetry.percentage if self._battery_source == "external"
                else _clamp01(battery_estimate.filtered_percentage))
            battery_state_text = battery_state_label(
                ready=bool(battery_telemetry.ready),
                fresh=bool(battery_telemetry.fresh),
                link_fresh=battery_link_fresh,
                suspect=bool(battery_telemetry.suspect),
                mission_guard_state=battery_estimate.mission_guard_state,
                voltage_v=float(battery_estimate.filtered_voltage_v),
                low_voltage_v=self._battery_low_voltage,
                critical_voltage_v=self._battery_critical_voltage,
                minimum_voltage_v=self._battery_empty_voltage,
            )
            battery_payload = battery_telemetry.as_dict()
            battery_payload.update(
                {
                    "raw_voltage_v": float(battery_estimate.raw_voltage_v),
                    "filtered_voltage_v": float(battery_estimate.filtered_voltage_v),
                    "loaded_voltage_fast_v": float(battery_estimate.loaded_voltage_fast_v),
                    "loaded_voltage_slow_v": float(battery_estimate.loaded_voltage_slow_v),
                    "recovered_voltage_v": float(battery_estimate.recovered_voltage_v),
                    "soc_voltage_v": float(battery_estimate.soc_voltage_v),
                    "link_age_s": battery_link_age_s,
                    "link_fresh": bool(battery_link_fresh),
                    "percentage": battery_percentage,
                    "raw_percentage": float(battery_estimate.raw_percentage),
                    "filtered_percentage": float(battery_estimate.filtered_percentage),
                    "operator_soc_pct": float(battery_estimate.operator_soc_pct),
                    "traction_active": bool(battery_estimate.traction_active),
                    "state": battery_state_text,
                    "low_voltage_v": self._battery_low_voltage,
                    "critical_voltage_v": self._battery_critical_voltage,
                    "full_voltage_v": self._battery_full_voltage,
                    "empty_voltage_v": self._battery_empty_voltage,
                    "return_home_recommended": bool(
                        battery_estimate.return_home_recommended
                    ),
                    "mission_guard_state": str(battery_state_text),
                    "loaded_low_threshold_v": float(
                        self._battery_estimator.loaded_low_threshold_v
                    ),
                    "recovered_low_threshold_v": float(
                        self._battery_estimator.recovered_low_threshold_v
                    ),
                    "loaded_low_persist_s": float(
                        battery_estimate.loaded_low_persist_s
                    ),
                    "recovered_low_persist_s": float(
                        battery_estimate.recovered_low_persist_s
                    ),
                    "operator_soc_model": str(
                        battery_estimate.operator_model_name
                    ),
                    "mission_guard_model": str(
                        battery_estimate.mission_guard_model_name
                    ),
                    "soc_model": str(battery_estimate.operator_model_name),
                }
            )

            if self._battery_source == "external":
                battery_payload.update({
                    "percentage": battery_percentage,
                    "raw_percentage": battery_percentage,
                    "filtered_percentage": battery_percentage,
                    "operator_soc_pct": 100 * battery_percentage,
                    "operator_soc_model": "bms_capacity_ratio",
                    "soc_model": "bms_capacity_ratio",
                })
            battery_msg = BatteryState()
            battery_msg.header.stamp = self.get_clock().now().to_msg()
            battery_msg.present = bool(battery_telemetry.ready)
            battery_msg.voltage = float(battery_estimate.filtered_voltage_v)
            battery_msg.percentage = battery_percentage
            battery_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
            battery_msg.power_supply_health = (
                BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE
                if bool(battery_telemetry.suspect)
                else BatteryState.POWER_SUPPLY_HEALTH_GOOD
            )
            battery_msg.power_supply_technology = (
                BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
            )

            if self._battery_source == "external":
                battery_msg = deepcopy(battery_telemetry.message)
                if not battery_link_fresh:
                    battery_msg.present = False
                    battery_msg.percentage = math.nan
                    battery_msg.voltage = math.nan
                    battery_msg.current = math.nan
                    battery_payload["percentage"] = None
                    battery_payload["operator_soc_pct"] = None
                    battery_payload["raw_percentage"] = None
                    battery_payload["filtered_percentage"] = None
            battery_guard_msg = BatteryMissionGuard()
            battery_guard_msg.stamp = self.get_clock().now().to_msg()
            battery_guard_msg.ready = bool(battery_telemetry.ready)
            battery_guard_msg.fresh = bool(
                battery_telemetry.fresh and battery_link_fresh
            )
            battery_guard_msg.traction_active = bool(
                battery_estimate.traction_active
            )
            battery_guard_msg.return_home_recommended = bool(
                battery_estimate.return_home_recommended
            )
            battery_guard_msg.state = str(battery_state_text)
            battery_guard_msg.raw_voltage_v = float(battery_estimate.raw_voltage_v)
            battery_guard_msg.loaded_voltage_fast_v = float(
                battery_estimate.loaded_voltage_fast_v
            )
            battery_guard_msg.loaded_voltage_slow_v = float(
                battery_estimate.loaded_voltage_slow_v
            )
            battery_guard_msg.recovered_voltage_v = float(
                battery_estimate.recovered_voltage_v
            )
            battery_guard_msg.operator_soc_pct = float(
                100 * battery_percentage
                if self._battery_source != "external" or battery_link_fresh else math.nan
            )
            battery_guard_msg.loaded_low_threshold_v = float(
                self._battery_estimator.loaded_low_threshold_v
            )
            battery_guard_msg.recovered_low_threshold_v = float(
                self._battery_estimator.recovered_low_threshold_v
            )
            battery_guard_msg.loaded_low_persist_s = float(
                battery_estimate.loaded_low_persist_s
            )
            battery_guard_msg.recovered_low_persist_s = float(
                battery_estimate.recovered_low_persist_s
            )
            battery_guard_msg.model_name = str(
                battery_estimate.mission_guard_model_name
            )
        if self._battery_source == "external" and battery_telemetry is None:
            self._battery_estimator.break_continuity()
            battery_msg = BatteryState()
            battery_msg.header.stamp = self.get_clock().now().to_msg()
            battery_msg.present = False
            battery_msg.voltage = math.nan
            battery_msg.percentage = math.nan
            battery_msg.current = math.nan
            battery_guard_msg = BatteryMissionGuard()
            battery_guard_msg.stamp = self.get_clock().now().to_msg()
            battery_guard_msg.state = "UNAVAILABLE"
            battery_guard_msg.return_home_recommended = self._battery_estimator.guard_latched
            battery_guard_msg.operator_soc_pct = math.nan
            battery_payload = {"source": "external_bms", "ready": False,
                               "fresh": False, "state": "UNAVAILABLE",
                               "percentage": None}
        payload = {
            "source": self._last_source,
            "telemetry": telemetry.as_dict() if telemetry is not None else None,
            "battery": battery_payload,
            "stats": asdict(stats),
            "requested_auto_command": asdict(self._auto_cmd),
            "ackermann_limits": {
                "wheelbase_m": self._wheelbase_m,
                "steering_limit_deg": math.degrees(self._steering_limit_rad),
                "operational_steering_limit_deg": math.degrees(
                    self._operational_steering_limit_rad
                ),
                "manual_operational_steering_limit_deg": math.degrees(
                    self._manual_operational_steering_limit_rad
                ),
                "effective_steering_limit_deg": math.degrees(
                    self._effective_steering_limit_rad
                ),
                "manual_effective_steering_limit_deg": math.degrees(
                    self._manual_effective_steering_limit_rad
                ),
            },
            "timestamp": time.time(),
        }
        reader = getattr(self._client, "sensor_history", None)
        health = reader() if reader else {"fresh": False, "active": None}
        payload["sensor_health"] = health
        take_steering = getattr(self._client, "take_steering", None)
        steering = take_steering() if take_steering else []
        if steering:
            payload["steering_samples"] = steering
        take = getattr(self._client, "take_traction", None)
        rows = take() if take else []
        if rows:
            payload["traction_samples"] = rows
            for row in rows:
                self._hall_patterns.add(row)
                delta = row["delta"]
                fault = delta and any(delta[k] for k in ("repeat", "zero", "seven", "jump"))
                now = time.monotonic()
                if fault:
                    self._trace_fault = row
                elapsed = now - getattr(self, "_trace_logged", -30.0)
                anomaly = getattr(self, "_trace_fault", None)
                if anomaly and elapsed >= 1:
                    self.get_logger().info("ESP32_TRACTION " + json.dumps(
                        anomaly, separators=(",", ":")))
                    self._trace_logged = now
                    self._trace_fault = None
                if now - self._last_patterns >= 30:
                    self.get_logger().info("HALL_PATTERNS " + json.dumps(
                        self._hall_patterns.flush(), separators=(",", ":")))
                    self._last_patterns = now
        # Drain at most one new event per telemetry tick, outside RX/TX locks.
        if reader:
            event = self._client.next_sensor_event()
            if event:
                self.get_logger().info("ESP32_SENSOR " + json.dumps(event, separators=(",", ":")))
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=True)
        self._telemetry_pub.publish(msg)

        self._drive_telemetry_pub.publish(self._drive_message(telemetry, command_state))

        if battery_msg is not None:
            self._battery_state_pub.publish(battery_msg)
        if battery_guard_msg is not None:
            self._battery_guard_pub.publish(battery_guard_msg)

    def _wheel_tick(self) -> None:
        telemetry = self._client.get_latest_telemetry()
        if telemetry is None or (self._transport_backend == "sim_gazebo" and not telemetry.ready):
            return
        rx = telemetry.rx_monotonic_s
        age = time.monotonic() - rx
        if not math.isfinite(age) or age < 0.0:
            return
        fresh = age <= self._telemetry_stale_timeout_s
        if fresh and self._last_wheel_rx is not None and rx <= self._last_wheel_rx:
            return
        msg = self._drive_message(telemetry, self._client.get_command_state())
        if msg.fresh:
            # Gazebo uses the ROS sampling tick like drive_telemetry. Wall
            # elapsed time is not a duration on the accelerated sim clock.
            if self._transport_backend == "uart":
                msg.stamp = (self.get_clock().now() - Duration(seconds=age)).to_msg()
            self._last_wheel_rx = rx
        # Preserve the existing zero-velocity handling for stale telemetry.
        self._wheel_pub.publish(msg)

    def _drive_message(self, telemetry, command_state) -> DriveTelemetry:
        drive_msg = DriveTelemetry()
        drive_msg.stamp = self.get_clock().now().to_msg()
        telemetry_age_s = None
        if telemetry is not None:
            telemetry_age_s = max(0.0, time.monotonic() - float(telemetry.rx_monotonic_s))
        drive_msg.ready = bool(telemetry.ready) if telemetry is not None else False
        drive_msg.fresh = (
            telemetry is not None
            and telemetry_age_s is not None
            and telemetry_age_s <= self._telemetry_stale_timeout_s
        )
        drive_msg.drive_enabled = bool(command_state.get("drive_enabled", False))
        drive_msg.estop = bool(telemetry.estop_active) if telemetry is not None else bool(
            command_state.get("estop", False)
        )
        drive_msg.reverse_requested = float(command_state.get("speed_mps", 0.0)) < 0.0
        drive_msg.speed_valid = telemetry is not None and telemetry.speed_mps is not None
        drive_msg.steer_valid = telemetry is not None and telemetry.steer_deg is not None
        drive_msg.control_source = (
            telemetry.control_source.name if telemetry is not None else "NONE"
        )
        drive_msg.speed_mps_measured = (
            float(telemetry.speed_mps) if drive_msg.speed_valid else 0.0
        )
        drive_msg.steer_deg_measured = (
            float(telemetry.steer_deg) if drive_msg.steer_valid else 0.0
        )
        drive_msg.brake_applied_pct = (
            int(telemetry.brake_applied_pct) if telemetry is not None else 0
        )
        return drive_msg

    def destroy_node(self) -> bool:
        if getattr(self, "_patrol", None):
            self._patrol.close()
        self._client.stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControllerServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
