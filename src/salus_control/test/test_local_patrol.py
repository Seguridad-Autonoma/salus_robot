import socket
import struct
from threading import Event
import time

import pytest

from salus_control.local_patrol import Lease, transaction
from salus_control.steering_observer import MotionIneligible, NotDispatched


def test_supervisor_lost_even_if_queued_or_disconnected():
    a, b = socket.socketpair(type=socket.SOCK_SEQPACKET)
    with a, b:
        lease = Lease(a, Event())
        b.send(struct.pack('d', time.monotonic() - .41))
        with pytest.raises(RuntimeError):
            lease.check()
        b.close()
        with pytest.raises(RuntimeError):
            lease.check()


def test_local_ticket_does_not_wait_for_ros_service_or_send_twice():
    calls = []
    waits = []

    def uart(ticket, op, data):
        calls.append(ticket)
        return 42, b'ack' if len(calls) == 3 else None

    assert transaction(uart, waits.append, 14, b'x') == b'ack'
    assert calls == [0, 42, 42]
    assert sum(waits) <= .01


@pytest.mark.parametrize('message, error', [
    ('not sent before dispatch deadline', NotDispatched),
    ('patrol motion ineligible', MotionIneligible),
    ('no acknowledgement before timeout', ValueError),
])
def test_only_known_unsent_cases_recover(message, error):
    def uart(ticket, op, data):
        if not ticket:
            return 7, None
        raise ValueError(f'steering UART ticket {ticket}: {message}')

    with pytest.raises(error):
        transaction(uart, lambda _: None, 14, b'x')


def test_controller_worker_with_ros_executor_and_local_stop(monkeypatch):
    import rclpy
    from rclpy.context import Context
    from types import SimpleNamespace
    from salus_control import local_patrol as local
    from salus_control.steering_maintenance_cli import Observer

    context = Context()
    rclpy.init(context=context)
    calls = []
    active = Event()
    done = Event()
    errors = []

    def uart(ticket, op, data):
        calls.append(op)
        return 1, b'7f0766ab' if op == 11 else bytes(8)

    def observe(client, mode, duration):
        assert client.continuous.mission == 'mission'
        assert not hasattr(client, 'client')
        while True:
            client.wait(.02)
            client.request(14, b'test')
            active.set()

    def supervise():
        try:
            local.supervise(400)
        except (RuntimeError, OSError) as exc:
            errors.append(str(exc))
        finally:
            done.set()

    monkeypatch.setattr(local, 'address', lambda: f'\0test-patrol-{id(context)}')
    monkeypatch.setattr(Observer, 'patrol_identity', lambda self: 'mission')
    monkeypatch.setattr(local.policy, 'observe', observe)
    controller = SimpleNamespace(
        context=context, _remote_stop_active=False, _client=SimpleNamespace(
            steering_transaction=uart), get_logger=lambda: SimpleNamespace(warning=print))
    patrol = local.ControllerPatrol(controller)
    try:
        local.threading.Thread(target=supervise, daemon=True).start()
        assert active.wait(3), errors
        time.sleep(.42)
        assert not done.is_set(), errors
        with pytest.raises(RuntimeError, match='unavailable'):
            local.supervise(400)
        local.supervise()
        assert done.wait(1)
        assert len(errors) == 1
        assert calls[:2] == [11, 0] and calls.count(14) > 1
        assert not patrol.busy()
    finally:
        patrol.close()
        context.shutdown()


def test_local_renewal_keeps_running_without_ros_ticket_service(monkeypatch):
    from types import SimpleNamespace
    from salus_control import local_patrol as local

    now = [0.]
    writes = []
    ack = [None]
    token = 1
    stopped = [False]

    def wait(seconds):
        now[0] += seconds

    def uart(ticket, op, data):
        nonlocal token
        if ticket:
            if now[0] + 1e-9 < ack[0]:
                return ticket, None
            return ticket, struct.pack('<BBBIB', 0, 5, 1, token, 4)
        if op == 14:
            writes.append(now[0])
            ack[0] = now[0] + .25
            return 9, None
        if op == 15:
            token += 1
            stopped[0] = True
        return 10, struct.pack('<BBBIB', 0, 0, 2 if stopped[0] else 3, token, 4)

    def check(start):
        if len(writes) == 20:
            raise RuntimeError('test end')

    from salus_control.steering_recovery import PatrolRecovery
    observer = SimpleNamespace(
        wait=wait, request=lambda op, data=b'': transaction(uart, wait, op, data),
        active_code=lambda: 130, check_autonomous=check, recovery=PatrolRecovery())
    monkeypatch.setattr(local.time, 'monotonic', lambda: now[0])
    with pytest.raises(RuntimeError, match='test end'):
        local.policy.observe(observer, 'patrulla', None, clock=lambda: now[0])
    assert len(writes) == 20 and stopped[0]
    assert max(b - a for a, b in zip(writes, writes[1:])) < .26


def test_controller_logs_first_veto_after_cleanup(monkeypatch):
    import json
    from types import SimpleNamespace
    import rclpy
    from rclpy.context import Context
    from salus_control import local_patrol as local
    from salus_control.steering_maintenance_cli import Observer

    context = Context()
    rclpy.init(context=context)
    events = []

    def uart(ticket, op, data):
        return 1, b'7f0766ab' if op == 11 else bytes(8)

    def observe(client, mode, duration):
        client.patrol_identity()
        client.request(11)
        client.on_controller(SimpleNamespace(data=json.dumps({
            'timestamp': time.time(),
            'telemetry': {'pi_fresh': True, 'estop_active': True, 'failsafe_active': False},
        })))
        try:
            client.continuous.check(time.monotonic())
        finally:
            client.request(15)
            events.append('cleanup')

    monkeypatch.setattr(Observer, 'patrol_identity', lambda self: 'mission')
    monkeypatch.setattr(local.policy, 'observe', observe)
    controller = SimpleNamespace(
        context=context, _remote_stop_active=False, _client=SimpleNamespace(
            steering_transaction=uart), get_logger=lambda: SimpleNamespace(warning=events.append))
    try:
        with pytest.raises(RuntimeError, match='continuous patrol safety veto'):
            local.run_session(controller, None, 400, None)
        assert len(events) == 2 and events[0] == 'cleanup'
        assert events[1].startswith('PATROL_VETO ')
        report = json.loads(events[1].split(' ', 1)[1])
        assert report['cause'] == 'link.estop'
        assert report['timing']['uart_op'] == 11
        assert 'mission_ms' in report['timing']
        assert 'link_dispatch_ms' in report['timing']
    finally:
        context.shutdown()


def test_discovery_processes_callbacks_instead_of_blocking():
    from types import SimpleNamespace
    from salus_control.steering_maintenance_cli import Observer
    calls = []
    client = SimpleNamespace(
        patrol_client=SimpleNamespace(service_is_ready=lambda: len(calls) == 6),
        wait=calls.append)
    Observer.wait_for_mission_service(client)
    assert len(calls) == 6
    assert max(calls) <= .05
