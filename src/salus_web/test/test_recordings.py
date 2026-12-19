import json
import time
from types import SimpleNamespace
from pathlib import Path

import pytest
from salus_web import recordings
from salus_web.protocol import is_controlled_operation, parse_request, validate_request


def manager(tmp_path):
    return recordings.Recordings({"state_file": str(tmp_path / "state.json"),
        "root": str(tmp_path / "videos"), "api": "http://127.0.0.1:9997",
        "playback": "http://127.0.0.1:9996", "public_url": "http://127.0.0.1:8790"})


def test_control_requires_operator_lease():
    for op in ("recordings_start", "recordings_stop"):
        assert is_controlled_operation(validate_request(parse_request({"op": op})))
    assert not is_controlled_operation(validate_request(parse_request({"op": "recordings_list"})))


def test_restart_preserves_manual_and_unknown_mission(tmp_path):
    m = manager(tmp_path)
    m.manual(True)
    m.observe(True)
    restored = manager(tmp_path)
    assert restored.status()["requested"]
    restored.manual(False)
    assert restored.status()["requested"]
    restored.observe(False)
    assert restored.status()["tail_seconds"] == 30


def test_catalog_limits_duration_and_signs_downloads(tmp_path, monkeypatch):
    monkeypatch.setattr(recordings, "http_json", lambda *args: [{"start": "2026-10-24T00:00:00Z", "duration": 1300}])
    result = manager(tmp_path).catalog({"camera": "main", "start": "2026-10-24T00:00:00Z", "end": "2026-10-25T00:00:00Z"})
    assert [r["duration"] for r in result["items"]] == [100, 600, 600]
    assert all("&sig=" in r["url"] for r in result["items"])


def test_bad_catalog_input(tmp_path):
    with pytest.raises(ValueError):
        manager(tmp_path).catalog({"camera": "../secrets"})
    with pytest.raises(ValueError):
        manager(tmp_path).catalog({"start": "2026-10-24", "end": "2026-10-25"})


def test_low_disk_never_deletes_newest_or_symlink(tmp_path, monkeypatch):
    m = manager(tmp_path)
    folder = m.root / "rec_cam3"
    folder.mkdir(parents=True)
    older, newest = folder / "a.mp4", folder / "b.mp4"
    older.write_bytes(b"old")
    newest.write_bytes(b"new")
    import os
    os.utime(older, (1, 1))
    os.utime(newest, (2, 2))
    (folder / "c.mp4").symlink_to(older)
    monkeypatch.setattr(recordings.shutil, "disk_usage", lambda _: type("Usage", (), {"free": 0})())
    m.maintain_disk()
    assert not older.exists()
    assert newest.exists()
    assert (folder / "c.mp4").is_symlink()
    assert not m.disk_ok


def test_camera_failure_not_reported_as_recording(tmp_path, monkeypatch):
    m = manager(tmp_path)
    m.manual(True)
    def unavailable(*args):
        raise OSError("offline")
    monkeypatch.setattr(recordings, "http_json", unavailable)
    m.tick()
    assert all(not c["recording"] and c["error"] for c in m.status()["cameras"])


def test_download_rejects_unsigned_requests(tmp_path):
    import urllib.error
    import urllib.request
    m = manager(tmp_path)
    m.config.update(bind="127.0.0.1", port=0)
    m.start()
    try:
        url = 'http://127.0.0.1:%s/download?sig=invalid' % m.server.server_port
        with pytest.raises(urllib.error.HTTPError) as result:
            urllib.request.urlopen(url, timeout=2)
        assert result.value.code == 403
    finally:
        m.close()


@pytest.mark.parametrize("fraction", ["1", "12", "12345", "123456789"])
def test_mediamtx_rfc3339nano_fraction_precision(fraction):
    assert recordings.timestamp('2026-10-24T17:18:18.' + fraction + '-03:00').microsecond == int(fraction[:6].ljust(6, '0'))


def test_space_cleanup_does_not_follow_camera_directory_symlinks(tmp_path, monkeypatch):
    m = manager(tmp_path)
    outside = tmp_path / 'outside'
    outside.mkdir()
    (outside / 'a.mp4').write_bytes(b'preserve')
    (outside / 'b.mp4').write_bytes(b'preserve')
    m.root.mkdir()
    (m.root / 'rec_cam3').symlink_to(outside, target_is_directory=True)
    monkeypatch.setattr(recordings.shutil, 'disk_usage', lambda _: type('Usage', (), {'free': 0})())
    m.maintain_disk()
    assert (outside / 'a.mp4').exists()


def test_missing_interface_does_not_block_start_and_proxy_recovers(tmp_path, monkeypatch):
    import errno
    import threading
    m = manager(tmp_path)
    m.config.update(bind="100.64.0.1", port=8790)
    attempts = []
    recovered = threading.Event()
    stopped = threading.Event()
    class Server:
        def serve_forever(self):
            recovered.set()
            stopped.wait(3)
        def shutdown(self):
            stopped.set()
        def server_close(self):
            pass
    def bind(address, handler):
        attempts.append(address)
        if len(attempts) <= 2:
            raise OSError(errno.EADDRNOTAVAIL, "interface not ready")
        return Server()
    monkeypatch.setattr(recordings, "ThreadingHTTPServer", bind)
    monkeypatch.setattr(m, "tick", lambda: None)
    m.start()
    try:
        assert recovered.wait(4), "download proxy did not retry"
        assert m.worker.is_alive()
        assert attempts == [("100.64.0.1", 8790)] * 3
        assert m.server is not None
    finally:
        m.close()
    count = len(attempts)
    assert not m.worker.is_alive()
    assert len(attempts) == count


def test_proxy_bind_conflict_is_not_silently_hidden(tmp_path, monkeypatch):
    import errno
    m = manager(tmp_path)
    m.config.update(bind="127.0.0.1", port=8790)
    def conflict(*args):
        raise OSError(errno.EADDRINUSE, "already owned")
    monkeypatch.setattr(recordings, "ThreadingHTTPServer", conflict)
    with pytest.raises(OSError) as error:
        m.start()
    assert error.value.errno == errno.EADDRINUSE
    m.close()


def test_incident_download_validates_signature_and_expiry(tmp_path, monkeypatch):
    import io
    import shutil
    import tarfile
    from urllib.error import HTTPError
    from urllib.request import urlopen

    capture = "a" * 32
    folder = tmp_path / "incidents" / capture
    folder.mkdir(parents=True)
    (folder / "manifest.json").write_text('{"status":"partial"}')
    for name in ("closed", "open", "copy.pending"):
        (folder / name).mkdir()
        (folder / name / "test.db3").write_bytes(b"test")
        if name != "open":
            (folder / name / "segment.json").write_text("{}")
    m = manager(tmp_path)
    m.config.update(bind="127.0.0.1", port=0)
    monkeypatch.setattr(m, "tick", lambda: None)
    m.start()
    try:
        m.config["public_url"] = f"http://127.0.0.1:{m.server.server_port}"
        response = m.incident_link(tmp_path, capture)
        assert response["status"] == "partial"
        with urlopen(response["url"], timeout=2) as downloaded:
            with tarfile.open(fileobj=io.BytesIO(downloaded.read())) as archive:
                assert set(archive.getnames()) == {
                    f"{capture}/manifest.json", f"{capture}/closed/segment.json",
                    f"{capture}/closed/test.db3",
                }
        clock = time.time()
        monkeypatch.setattr(recordings.time, "time", lambda: clock + 301)
        with pytest.raises(HTTPError) as error:
            urlopen(response["url"], timeout=2)
        assert error.value.code == 403
        shutil.rmtree(folder)
        assert m.incident_link(tmp_path, capture) == {"status": "expired"}
        with pytest.raises(ValueError):
            m.incident_link(tmp_path, "../outside")
    finally:
        m.close()


@pytest.mark.parametrize("free", [20 * 1024**3, 135 * 1024**3])
def test_enough_space_skips_camera_scan_and_recovers_status(tmp_path, monkeypatch, free):
    m = manager(tmp_path)
    m.disk_ok = False

    def usage(root):
        assert root == m.root and root.is_dir()
        return SimpleNamespace(free=free)

    monkeypatch.setattr(recordings.shutil, "disk_usage", usage)
    monkeypatch.setattr(Path, "glob", lambda *_: pytest.fail("unexpected recording scan"))
    m.maintain_disk()
    assert m.status()["disk_ok"]


def test_cleanup_stops_at_threshold_and_preserves_recent_segments(tmp_path, monkeypatch):
    import os

    m = manager(tmp_path)
    folder = m.root / "rec_cam3"
    folder.mkdir(parents=True)
    paths = [folder / f"{i}.mp4" for i in range(4)]
    now = time.time()
    for path, stamp in zip(paths, (1, 2, now - 30, now)):
        path.touch()
        os.utime(path, (stamp, stamp))
    limit = 20 * 1024**3
    monkeypatch.setattr(recordings.shutil, "disk_usage",
                        lambda _: SimpleNamespace(free=limit - int(paths[0].exists())))
    m.maintain_disk()
    assert [p.exists() for p in paths] == [False, True, True, True]
    assert m.status()["disk_ok"]
    monkeypatch.setattr(recordings.shutil, "disk_usage", lambda _: SimpleNamespace(free=0))
    m.maintain_disk()
    assert [p.exists() for p in paths] == [False, False, True, True]
    assert not m.status()["disk_ok"]


def test_disk_error_and_recovery_keep_manual_request_and_camera_status(tmp_path, monkeypatch):
    from unittest.mock import Mock

    m = manager(tmp_path)
    m.manual(True)
    usage = Mock(side_effect=[OSError("unavailable"), SimpleNamespace(free=25 * 1024**3)])
    monkeypatch.setattr(recordings.shutil, "disk_usage", usage)
    monkeypatch.setattr(recordings, "http_json", lambda *_: {"ready": True})
    launch = Mock()
    monkeypatch.setattr(recordings.subprocess, "Popen", launch)
    m.tick()
    assert not m.status()["disk_ok"] and m.status()["requested"]
    launch.assert_not_called()
    m.tick()
    assert launch.call_count == len(recordings.CAMERAS)
    assert m.status()["disk_ok"] and m.status()["manual"]
    assert not any(c["recording"] for c in m.status()["cameras"])
    for camera in recordings.CAMERAS.values():
        (m.root / camera).mkdir()
        (m.root / camera / "active.mp4").write_bytes(b"video")
    assert all(c["recording"] for c in m.status()["cameras"])
