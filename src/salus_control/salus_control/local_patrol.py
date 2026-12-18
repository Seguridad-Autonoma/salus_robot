"""Controller-local continuous steering. Only supervision crosses the Unix socket."""
import json
import os
import socket
import struct
import sys
import threading
import time

from . import steering_observer as policy
from .steering_curvature import WINDOWS_MS


def address():
    namespace = os.stat('/proc/self/ns/pid').st_ino
    domain = os.getenv('ROS_DOMAIN_ID', '0')
    return f'\0salus.patrol.v1.{namespace}.{domain}.{os.getuid()}'


def check_peer(sock):
    _, uid, _ = struct.unpack('3i', sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    if uid != os.getuid():
        raise PermissionError('unexpected patrol peer')


class Lease:
    def __init__(self, sock, cancelled):
        self.sock = sock
        self.cancelled = cancelled
        self.last = time.monotonic()

    def check(self):
        for _ in range(16):
            try:
                raw = self.sock.recv(9, socket.MSG_DONTWAIT)
            except BlockingIOError:
                break
            if len(raw) != 8:
                raise RuntimeError('patrol supervisor disconnected')
            stamp, = struct.unpack('d', raw)
            if not (self.last <= stamp <= time.monotonic() and stamp - self.last < .38):
                raise RuntimeError('invalid patrol heartbeat')
            self.last = stamp
        if self.cancelled.is_set() or time.monotonic() - self.last >= .38:
            raise RuntimeError('patrol supervision ended')


def transaction(uart, wait, operation, payload):
    ticket = 0
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        try:
            ticket, result = uart(ticket, operation, payload)
        except ValueError as exc:
            if ticket and operation == policy.CONFIGURE:
                prefix = f'steering UART ticket {ticket}: '
                if str(exc) == prefix + 'not sent before dispatch deadline':
                    raise policy.NotDispatched(str(exc)) from exc
                if str(exc) == prefix + 'patrol motion ineligible':
                    raise policy.MotionIneligible(str(exc)) from exc
            raise
        if result is not None:
            return bytes(result)
        wait(.005)
    raise RuntimeError('local steering transaction timed out')


def supervise(window=None, loop=None):
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as sock:
        sock.settimeout(1)
        try:
            sock.connect(address())
        except ConnectionRefusedError:
            if window is None:
                return  # Legacy controller. Still perform verified STOP via ROS.
            raise
        check_peer(sock)
        sock.sendall(json.dumps([window, loop, time.monotonic()]).encode())
        if window is not None:
            response = sock.recv(2048)
            if response != b'ready':
                raise RuntimeError(response.decode().lstrip('!') or 'controller unavailable')
        sock.settimeout(.075)
        until = time.monotonic() + 4
        while True:
            if window is not None:
                sock.sendall(struct.pack('d', time.monotonic()))
            try:
                data = sock.recv(2048)
            except socket.timeout:
                if window is None and time.monotonic() >= until:
                    raise RuntimeError('controller still stopping')
                continue
            if not data:
                raise RuntimeError('patrol controller disconnected')
            if data == b'stopped' and window is None:
                return
            if data.startswith(b'!'):
                raise RuntimeError(data[1:].decode())
            print(data.decode(), file=sys.stderr, flush=True)


class ControllerPatrol:
    def __init__(self, controller):
        self.controller = controller
        self.closed = threading.Event()
        self.cancel = threading.Event()
        self.worker = None
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.listener.bind(address())
        self.listener.listen(2)
        self.listener.settimeout(.2)
        self.thread = threading.Thread(target=self.listen, daemon=True)
        self.thread.start()

    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def close(self):
        self.closed.set()
        self.cancel.set()
        self.thread.join(1)
        self.listener.close()
        if self.busy():
            self.worker.join(2)

    def listen(self):
        while not self.closed.is_set():
            try:
                sock, _ = self.listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                check_peer(sock)
                sock.settimeout(.25)
                window, loop, stamp = json.loads(sock.recv(1024))
                if not 0 <= time.monotonic() - stamp < .38:
                    raise ValueError('expired patrol command')
                if window is None:
                    self.cancel.set()
                    if self.busy():
                        self.worker.join(2)
                    if self.busy():
                        raise ValueError('controller still stopping')
                    sock.sendall(b'stopped')
                elif (window not in WINDOWS_MS or self.busy() or self.closed.is_set()
                      or self.controller._remote_stop_active or
                      (loop is not None and (not isinstance(loop, str) or not loop.strip()))):
                    raise ValueError('continuous patrol unavailable')
                else:
                    sock.sendall(b"ready")
                    sock.setblocking(False)
                    self.cancel.clear()
                    lease = Lease(sock, self.cancel)
                    lease.last = stamp
                    self.worker = threading.Thread(target=self.run, args=(lease, window, loop),
                                                   daemon=True)
                    self.worker.start()
                    continue
            except (ValueError, TypeError, OSError) as exc:
                try:
                    sock.sendall(b'!' + str(exc).encode())
                except OSError:
                    pass
            sock.close()

    def run(self, lease, window, loop):
        with lease.sock:
            try:
                run_session(self.controller, lease, window, loop)
            except Exception as exc:
                self.controller.get_logger().warning(f'Continuous patrol ended: {exc}')
                try:
                    lease.sock.send(b'!' + str(exc).encode())
                except OSError:
                    pass


def run_session(controller, lease, window, loop):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from .steering_maintenance_cli import Observer, status
    from .continuous_patrol import ContinuousPatrol
    from .steering_recovery import PatrolRecovery, SensorPause

    class Display(policy.PatrolDisplay):
        def show(self, label, duration):
            super().show(label, duration)
            try:
                lease.sock.send(f'Compensación {label} {duration:.2f} s'.encode())
            except OSError:
                pass  # A status reader must never block renewal or STOP.

    class LocalObserver(Observer):
        def patrol_identity(self):
            started = time.monotonic()
            try:
                return super().patrol_identity()
            finally:
                if self.continuous:
                    self.continuous.timing["mission_ms"] = (time.monotonic() - started) * 1000

        def check(self):
            lease.check()
            if controller._remote_stop_active or not controller.context.ok():
                raise RuntimeError('controller stopping')

        def wait(self, seconds):
            self.check()
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                super().wait(min(.1, until - time.monotonic()))
                self.check()

        def request(self, operation, payload=b''):
            # Finish reading the outstanding ticket and allow verified STOP
            # even if the supervisor exits while waiting for its ACK.
            if operation == policy.CONFIGURE:
                self.check()
            started = time.monotonic()
            try:
                return transaction(controller._client.steering_transaction, super().wait,
                                   operation, payload)
            finally:
                if self.continuous:
                    self.continuous.timing.update(
                        uart_op=operation, uart_ms=(time.monotonic() - started) * 1000)

    node = rclpy.create_node('steering_patrol', context=controller.context,
                             use_global_arguments=False)
    executor = SingleThreadedExecutor(context=controller.context)
    try:
        executor.add_node(node)
        client = LocalObserver(node, executor)
        client.display = Display()
        client.initial_revision = client.request(11)
        if status(client.request(0))['temporary']:
            raise RuntimeError('temporary gain trial active')
        client.subscribe_plan(window, True)
        client.loop_id = loop
        client.continuous = ContinuousPatrol(client.patrol_identity())
        client.sensor_pause = SensorPause()
        client.recovery = PatrolRecovery()
        try:
            policy.observe(client, 'patrulla', None)
        finally:
            # Log off the renewal path, after the policy has attempted STOP.
            if client.continuous.veto:
                controller.get_logger().warning(
                    'PATROL_VETO ' + json.dumps(client.continuous.veto, separators=(',', ':')))
    finally:
        executor.shutdown()
        node.destroy_node()
