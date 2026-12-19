from salus_web.incident_watch import WriteWatch


def test_missing_start_stalled_recovery_and_deduplication():
    watch = WriteWatch(10.)
    assert watch.update(19.) is None
    assert watch.update(20.) == "INCIDENT_WRITE_STALLED"
    assert watch.update(21., False) is None
    assert watch.update(22., True) == "INCIDENT_WRITE_RESUMED"
    assert watch.update(24., True) is None
    assert watch.update(28.9) is None
    assert watch.update(29.) == "INCIDENT_WRITE_STALLED"
    assert watch.update(30.) is None


def test_explicit_sqlite_error_does_not_wait_for_timeout():
    watch = WriteWatch(0.)
    assert watch.update(1., True) is None
    assert watch.update(1.1, False) == "INCIDENT_WRITE_STALLED"
    assert watch.update(1.2, True) == "INCIDENT_WRITE_RESUMED"


def test_gateway_alert_history_reconnection_and_recovery():
    from threading import Lock
    from types import SimpleNamespace
    from unittest.mock import Mock
    from salus_web.ros_gateway import CockpitRosGateway

    sent = []
    bridge = SimpleNamespace(_lock=Lock(), _cache={}, _write_watch=WriteWatch(0.),
                             _history=Mock(), _emit=sent.append)
    for ok in (True, False, False):
        CockpitRosGateway._check_incident_write(bridge, SimpleNamespace(data=ok))
    alert, = sent
    assert alert["op"] == "nav_event"
    assert alert["event"]["level"] == "error"
    assert "Grabación" in alert["event"]["text"]
    assert CockpitRosGateway._cached_payload(bridge, "state")["alerts"] == [alert["event"]]
    CockpitRosGateway._check_incident_write(bridge, SimpleNamespace(data=True))
    assert sent[-1]["event"]["code"] == "INCIDENT_WRITE_RESUMED"
    assert not bridge._cache["alerts"]
    assert bridge._history.record.call_count == 2
