import struct

import pytest

from salus_control import steering_observer as observer
from salus_control.rpy_esp32_comms.steering_wire import encode_request
from salus_control.rpy_esp32_comms.transport import CommsClient


def reply(mode=0, reason=0, token=42):
    return struct.pack("<BBBIB", 0, mode, reason, token, 1)


class Device:
    def __init__(self):
        self.now = 0
        self.calls = []
        self.status = reply()
        self.fail = False

    def wait(self, duration):
        self.now += duration

    def check_autonomous(self, *, start):
        if not start and self.fail:
            raise RuntimeError("telemetry stale")

    def request(self, op, data=b""):
        self.calls.append((op, data))
        if op == 14:
            key, seq, mode, reserved = struct.unpack("<IHBB", data)
            assert (key, reserved) == (42, 128 if mode == 4 else 0)
            assert seq == sum(o == 14 for o, _ in self.calls)
            self.status = reply(mode, 1)
        elif op == 15:
            self.status = reply(0, 2, 43)
        elif op == 13 and data:
            assert data == b"\1"
            return struct.pack("<BBBHHb", 0, 0, 2, 70, 3, 0)
        else:
            assert op == 13
        return self.status


@pytest.mark.parametrize("name", observer.MODES)
def test_session_is_passive_and_confirms_stop(name):
    d = Device()
    result = observer.observe(d, name, 2, lambda: d.now)
    assert result["samples"] == 70 and result["proposals"] == 3
    assert [o for o, _ in d.calls] == [13, 14, 14, 14, 13, 15, 13, 13, 13]
    assert d.calls[1][1][6] == observer.MODES[name]


def test_lost_eligibility_stops_without_renewing():
    d = Device()
    d.fail = True
    with pytest.raises(RuntimeError, match="stale"):
        observer.observe(d, "simple", 10, lambda: d.now)
    assert [o for o, _ in d.calls] == [13, 14, 13, 15, 13]


@pytest.mark.parametrize("raw", [b"", bytes(8), b"\1" + bytes(7), reply()[:-1] + b"\5",
                                 reply(1, 1), reply(token=0), reply(0, 1)])
def test_unsupported_or_busy_never_sends_configuration(raw):
    d = Device()
    d.status = raw
    with pytest.raises((RuntimeError, ValueError)):
        observer.observe(d, "simple", 2, lambda: d.now)
    assert d.calls == [(13, b"")]


def test_ack_alone_is_not_confirmation():
    responses = iter([reply(1, 1), reply(0, 2, 43), reply(1, 1)])
    with pytest.raises(RuntimeError, match="not confirmed"):
        observer.stop(lambda op: next(responses))


def test_no_cleanup_of_changed_session():
    d = Device()
    d.status = reply(2, 1, 43)
    with pytest.raises(RuntimeError, match="changed"):
        observer.stop(d.request, 42)
    assert d.calls == [(13, b"")]


def test_transport_requires_matching_revision_and_capability():
    uart = CommsClient()
    uart._running = uart.steering_maintenance_enabled = True
    uart.steering_firmware_revision = b"abcde123"

    def exchange(op, response, data=b""):
        ticket, _ = uart.steering_transaction(0, op, data)
        uart._steering_transaction.sent = True
        frame = b"\xf2" + encode_request(ticket, op, response)[2:]
        uart._read_steering_response(frame)
        assert uart.steering_transaction(ticket, op, data) == (ticket, response)

    exchange(11, b"deadbeef")
    with pytest.raises(ValueError, match="compatibility"):
        uart.steering_transaction(0, 13, b"")
    exchange(11, b"abcde123")
    exchange(13, b"\1" + bytes(7))
    for op in (14, 15):
        with pytest.raises(ValueError, match="capability"):
            uart.steering_transaction(0, op, b"")
    exchange(13, reply())
    with pytest.raises(ValueError, match="session"):
        uart.steering_transaction(0, 14, bytes(8))
    exchange(14, reply(2, 1), struct.pack("<IHBB", 42, 1, 2, 0))
    exchange(15, reply(0, 2, 43))
    patrol = struct.pack("<IHBB", 43, 1, 5, 128)
    exchange(13, reply(0, 2, 43)[:-1] + b"\3")
    with pytest.raises(ValueError, match="active compensation"):
        uart.steering_transaction(0, 14, patrol)
    exchange(13, reply(0, 2, 43)[:-1] + b"\4")
    exchange(14, reply(5, 1, 43)[:-1] + b"\4", patrol)
    exchange(15, reply(0, 2, 44)[:-1] + b"\4")
    with pytest.raises(ValueError):
        encode_request(1, 16, b"")


def test_lost_link_is_not_a_confirmed_stop():
    class Offline(Device):
        def request(self, op, data=b""):
            if self.calls:
                raise OSError("link lost")
            return super().request(op, data)

    with pytest.raises(RuntimeError, match="stop unconfirmed"):
        observer.observe(Offline(), "simple", 2, lambda: 0)


def test_late_renewal_aborts_without_restarting():
    class Late(Device):
        def wait(self, duration):
            self.now += 2.1

    d = Late()
    with pytest.raises(RuntimeError, match="renewal late"):
        observer.observe(d, "doble", 10, lambda: d.now)
    assert [o for o, _ in d.calls] == [13, 14, 13, 15, 13]


def test_active_needs_v2():
    d = Device()
    with pytest.raises(RuntimeError, match="capability"):
        observer.observe(d, "adaptativa", 1, lambda: d.now)
    assert d.calls == [(13, b"")]


def test_active_plan_loss_cancels_session():
    class Active(Device):
        def request(self, op, data=b""):
            return super().request(op, data)[:7] + b"\2"

        def active_code(self):
            if self.now > 1.3:
                raise RuntimeError("plan stale")
            return 128

    d = Active()
    with pytest.raises(RuntimeError, match="plan stale"):
        observer.observe(d, "adaptativa", 2, lambda: d.now)
    assert d.calls[1] == (14, struct.pack("<IHBB", 42, 1, 4, 128))
    assert [o for o, _ in d.calls] == [13, 14, 13, 15, 13]


def test_no_automatic_recovery_with_old_firmware():
    d = Device()
    d.recover_plan = True
    d.status = reply()[:-1] + b"\2"
    with pytest.raises(RuntimeError, match="v3"):
        observer.observe(d, "adaptativa", 1, lambda: d.now)
    assert d.calls == [(13, b"")]


def test_patrol_is_separate_and_requires_v4():
    d = Device()
    d.status = reply()[:-1] + b"\3"
    with pytest.raises(RuntimeError, match="v4"):
        observer.observe(d, "patrulla", None, lambda: d.now)
    assert d.calls == [(13, b"")]
    with pytest.raises(ValueError):
        observer.observe(d, "patrulla", 60)
    with pytest.raises(ValueError):
        observer.observe(d, "adaptativa", 61)


def test_patrol_survives_counter_rollover_then_stops():
    class Patrol(Device):
        token = 0xffffffff
        renewals = 0
        mode = 0
        reason = 0

        def active_code(self):
            return 128

        def check_autonomous(self, *, start):
            if self.renewals >= 70000:
                raise RuntimeError("brake")

        def request(self, op, data=b""):
            if op == 14:
                key, seq, mode, code = struct.unpack("<IHBB", data)
                assert (mode, code, key) == (5, 128, self.token)
                assert seq == self.renewals % 65535 + 1
                self.renewals += 1
                self.mode, self.reason = 5, 1
                if seq == 65535:
                    self.token = 1
            elif op == 15:
                self.mode, self.reason, self.token = 0, 2, 2
            else:
                assert op == 13
            return struct.pack("<BBBIB", 0, self.mode, self.reason, self.token, 4)

    d = Patrol()
    with pytest.raises(RuntimeError, match="brake"):
        observer.observe(d, "patrulla", None, lambda: d.now)
    assert d.now == pytest.approx(1.2 + 70000 * 0.260)
    assert d.mode == 0 and d.reason == 2
