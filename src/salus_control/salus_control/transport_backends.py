from __future__ import annotations

import math
from pathlib import Path
import re

from rclpy.node import Node

from salus_control.control_logic import DesiredCommand
from salus_control.sim_gazebo_backend import SimGazeboBackend


def ota_revisions(setting: str | Path) -> tuple[bytes, ...]:
    """Accept one installed revision and at most one update or fallback."""
    if isinstance(setting, str):
        return (setting.encode("ascii"),) if setting else ()
    try:
        with setting.open("rb") as stream:
            data = stream.read(19)
    except OSError:
        return ()
    if not re.fullmatch(rb"[0-9a-f]{8}(?: [0-9a-f]{8})?\n", data):
        return ()
    return tuple(data.split())


class UartTransportBackend:
    def __init__(
        self,
        *,
        port: str,
        baud: int,
        tx_hz: float,
        max_speed_mps: float,
        max_reverse_mps: float,
    ) -> None:
        from salus_control.rpy_esp32_comms.transport import CommsClient

        self._client = CommsClient(
            port=port,
            baud=baud,
            tx_hz=tx_hz,
            max_speed_mps=max_speed_mps,
            max_reverse_mps=max_reverse_mps,
        )
        # Manual braking and optional path braking share one read-only
        # revision probe. Unknown firmware keeps the legacy E-stop.
        self._client.probe_path_brake = True

    @property
    def service_brake_compatible(self) -> bool:
        return self._client.path_brake_compatible

    def enable_steering_maintenance(
        self, firmware_revision: str, ota_revision: str | Path = ""
    ) -> None:
        self._ota_setting = ota_revision
        self._client.steering_firmware_revision = firmware_revision.encode("ascii")
        self._client.steering_maintenance_enabled = True

    def steering_transaction(self, ticket: int, operation: int, payload: bytes):
        # Load only on a revision request, outside both UART threads.
        if not ticket and operation == 11:
            self._client.ota_revisions = ota_revisions(self._ota_setting)
        return self._client.steering_transaction(ticket, operation, payload)

    def start(self) -> None:
        self._client.start(preserve_estop=True)

    def stop(self) -> None:
        self._client.stop(preserve_estop=True)

    def apply_command(self, cmd: DesiredCommand) -> None:
        self._client.apply_drive_command(
            drive_enabled=bool(cmd.drive_enabled),
            estop=bool(cmd.estop),
            speed_mps=float(cmd.speed_mps),
            steer_pct=int(cmd.steer_pct),
            brake_pct=int(cmd.brake_pct),
        )

    def take_steering(self):
        return self._client.take_steering()

    def take_traction(self):
        return self._client.take_traction()

    def next_sensor_event(self):
        return self._client.next_sensor_event()

    def sensor_history(self, detail=False):
        return self._client.sensor_history(detail)

    def get_latest_telemetry(self):
        return self._client.get_latest_telemetry()

    def get_latest_battery_telemetry(self):
        return self._client.get_latest_battery_telemetry()

    def get_stats(self):
        return self._client.get_stats()

    def get_command_state(self):
        return self._client.get_command_state()


def create_transport_backend(
    *,
    node: Node,
    transport_backend: str,
    serial_port: str,
    serial_baud: int,
    serial_tx_hz: float,
    max_speed_mps: float,
    max_reverse_mps: float,
    sim_cmd_vel_topic: str,
    sim_odom_topic: str,
    sim_joint_states_topic: str,
    sim_front_left_steer_joint: str,
    sim_front_right_steer_joint: str,
    sim_wheelbase_m: float,
    sim_track_width_m: float,
    sim_max_steering_angle_rad: float,
    sim_telemetry_timeout_s: float,
    sim_invert_actuation_steer_sign: bool,
    sim_invert_measured_steer_sign: bool,
    sim_max_joint_odom_steer_delta_deg: float,
):
    backend_name = str(transport_backend).strip().lower()
    if backend_name == "uart":
        return UartTransportBackend(
            port=serial_port,
            baud=serial_baud,
            tx_hz=serial_tx_hz,
            max_speed_mps=max_speed_mps,
            max_reverse_mps=max_reverse_mps,
        )
    if backend_name == "sim_gazebo":
        return SimGazeboBackend(
            node=node,
            tx_hz=serial_tx_hz,
            max_speed_mps=max_speed_mps,
            max_reverse_mps=max_reverse_mps,
            cmd_vel_topic=sim_cmd_vel_topic,
            odom_topic=sim_odom_topic,
            joint_states_topic=sim_joint_states_topic,
            front_left_steer_joint=sim_front_left_steer_joint,
            front_right_steer_joint=sim_front_right_steer_joint,
            wheelbase_m=sim_wheelbase_m,
            track_width_m=sim_track_width_m,
            max_steering_angle_rad=sim_max_steering_angle_rad,
            telemetry_timeout_s=sim_telemetry_timeout_s,
            invert_actuation_steer_sign=sim_invert_actuation_steer_sign,
            invert_measured_steer_sign=sim_invert_measured_steer_sign,
            max_joint_odom_delta_rad=math.radians(sim_max_joint_odom_steer_delta_deg),
        )
    raise ValueError(
        f"Unsupported transport_backend='{transport_backend}'. Expected 'uart' or 'sim_gazebo'."
    )
