"""Temporary ESP32 maintenance AP via the controller's existing UART owner."""
import argparse
import re
import time

from .rpy_esp32_comms.steering_wire import OTA_CLOSE, OTA_OPEN, OTA_STATUS

STATES = ('off', 'starting', 'ready', 'closing', 'held', 'fault', 'trial', 'recovery')


def exchange(request, action):
    def query(op, payload=b''):
        reply = request(op, payload)
        if len(reply) != 8 or reply[0] or reply[1] >= len(STATES):
            raise RuntimeError('invalid or rejected OTA maintenance request')
        return reply

    # The transport compares this reply with its configured firmware revision.
    revision = request(11)
    if not re.fullmatch(b'[0-9a-f]{8}', revision):
        raise RuntimeError('invalid ESP32 firmware revision')
    if action == 'probe':
        return revision
    status = query(OTA_STATUS)
    if action == 'status':
        return status
    op, initial, target = {
        'open': (OTA_OPEN, 'off', 'ready'),
        'close': (OTA_CLOSE, 'ready', 'off'),
    }[action]
    state = STATES[status[1]]
    if state == target:
        return status
    if state != initial or not any(status[4:]):
        raise RuntimeError(f'cannot {action} from {state}')
    query(op, status[4:])
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        time.sleep(.3)
        status = query(OTA_STATUS)
        if STATES[status[1]] == target:
            return status
        if STATES[status[1]] not in ('starting', 'closing', 'held'):
            break
    raise RuntimeError(f'OTA {action} unconfirmed, state={STATES[status[1]]}')


def describe(status):
    upload = 'blocked' if status[3] else 'unverified'
    return f'AP={STATES[status[1]]} reset_reason={status[2]} upload={upload}'


def main():
    import rclpy
    from .steering_maintenance_cli import Observer

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('probe', 'status', 'open', 'close'))
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('ota_window')
    try:
        observer = Observer(node)
        if not observer.client.wait_for_service(timeout_sec=3):
            raise RuntimeError('controller maintenance service unavailable')
        status = exchange(observer.request, args.action)
        print(f"firmware={status.decode('ascii')}" if args.action == 'probe' else describe(status))
    finally:
        node.destroy_node()
        rclpy.shutdown()
