import pytest

from salus_incident.contention import attempt


def test_no_retry_for_unrelated_io_errors():
    def fail():
        raise RuntimeError("disk I/O error")

    with pytest.raises(RuntimeError, match="disk I/O"):
        attempt(fail, pytest.fail, pytest.fail)


def test_shutdown_interrupts_backoff():
    calls = []

    def locked():
        calls.append("write")
        raise RuntimeError("SQLite error (5): database is locked")

    assert not attempt(locked, lambda delay: True, lambda: calls.append("warn"))
    assert calls == ["write", "warn"]
