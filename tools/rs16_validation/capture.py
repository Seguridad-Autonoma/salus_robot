"""Bounded passive ROS 2 Humble capture for #429, run only on explicit request."""
import argparse
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import tempfile
import time
from urllib.parse import urlencode
from urllib.request import build_opener, ProxyHandler

GIB = 2**30
RESERVE = 20 * GIB
LIMIT = 4 * GIB
TOPICS = """
/scan_3d /scan /scan_clean /perception/rs16_ring_support
/tf /tf_static /odometry/local /odometry/global /imu/data
/local_costmap/costmap_raw /global_costmap/costmap_raw
/plan /lookahead_collision_arc /path_health /controller_server/path_events
/nav_command_server/events /nav_command_server/telemetry /collision_monitor_state
/cmd_vel /cmd_vel_safe /cmd_vel_final /controller/drive_telemetry
""".split()


def utc():
    return datetime.now(timezone.utc).isoformat()


def media(path):
    # GET only, no proxies, credentials, camera connections or recording changes.
    with build_opener(ProxyHandler({})).open('http://127.0.0.1:' + path, timeout=2) as resp:
        return json.loads(resp.read(131072))


def camera_active():
    try:
        info = media('9997/v3/paths/get/rec_cam3')
        cfg = media('9997/v3/config/paths/get/rec_cam3')
        return bool(info.get('ready') and cfg.get('record'))
    except (OSError, ValueError, AttributeError):
        return False


def camera_periods(start, end):
    try:
        query = urlencode(dict(path='rec_cam3', start=start, end=end))
        return [dict(start=row['start'], duration=row['duration'])
                for row in media('9996/list?' + query)]
    except (OSError, ValueError, TypeError, KeyError):
        return None


def space_ok(root):
    return shutil.disk_usage(root).free >= RESERVE + LIMIT + GIB


def video_covers(periods, start, end):
    """Check continuous catalogue coverage, not just a running camera."""
    if not periods:
        return False
    try:
        parse = lambda value: datetime.fromisoformat(value.replace('Z', '+00:00')).timestamp()
        cursor = parse(start)
        for a, duration in sorted((parse(p['start']), float(p['duration'])) for p in periods):
            if a > cursor:
                return False
            cursor = max(cursor, a + duration)
        return cursor >= parse(end)
    except (TypeError, ValueError, AttributeError, KeyError):
        return False


def coverage(bag):
    # Read counts and one CDR sample only. Keep the full A/B analysis off the Jetson.
    import yaml
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2, PointField
    info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {r['topic_metadata']['name']: r['message_count']
              for r in info['topics_with_message_count']}
    required = '/scan_3d /scan /scan_clean /tf /tf_static /cmd_vel_final /path_health /odometry/local ' \
               '/local_costmap/costmap_raw /global_costmap/costmap_raw /lookahead_collision_arc'
    missing = [name for name in required.split() if not counts.get(name)]
    xyzirt = False
    if counts.get('/scan_3d'):
        path = next(bag.glob('*.db3'))
        db = sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)
        try:
            blob = db.execute("SELECT data FROM messages JOIN topics ON topic_id=topics.id "
                              "WHERE name='/scan_3d' LIMIT 1").fetchone()[0]
            sample = deserialize_message(blob, PointCloud2)
            fields = {f.name: f.datatype for f in sample.fields}
            xyzirt = (fields.get('ring') == PointField.UINT16 and
                      fields.get('timestamp') == PointField.FLOAT64 and
                      all(fields.get(k) == PointField.FLOAT32 for k in ('x', 'y', 'z')) and
                      sample.header.frame_id == 'lidar_link' and sample.width > 0)
        finally:
            db.close()
    return dict(counts=counts, missing=missing, xyzirt_sample=xyzirt)


def capture(root, duration):
    if not 5 <= duration <= 300:
        raise ValueError('Duration must be 5 to 300 seconds')
    if not root.is_dir() or not space_ok(root):
        raise RuntimeError('Need an existing state directory with at least 25 GiB free')
    previous = os.umask(0o077)
    try:
        with (root / '.rs16-capture.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            record(root, duration)
    finally:
        os.umask(previous)


def stop_recorder(child):
    # Keep a stuck recorder from continuing to fill the disk after the deadline.
    if child.poll() is not None:
        return
    for sig, timeout in ((signal.SIGINT, 15), (signal.SIGTERM, 5)):
        child.send_signal(sig)
        try:
            child.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            pass
    child.kill()
    child.wait()


def record(root, duration):
    dest = Path(tempfile.mkdtemp(prefix='rs16-429-', dir=root))
    print(dest, flush=True)
    bag = dest / 'bag'
    qos = {k: dict(history='keep_last', depth=10, reliability='best_effort',
                   durability='volatile') for k in TOPICS}
    qos['/tf_static'].update(durability='transient_local', reliability='reliable', depth=100)
    qos['/tf']['depth'] = 100
    qos['/global_costmap/costmap_raw']['depth'] = 2
    config = dest / 'qos.yaml'
    config.write_text(json.dumps(qos))
    cmd = ['nice', '-n', '8', 'ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(bag),
           '--max-cache-size', str(32*2**20), '--qos-profile-overrides-path', str(config),
           *TOPICS]
    meta = dict(camera='rec_cam3', camera_ready_start=camera_active(), start=utc(),
                requested_s=duration, topics=TOPICS, stop='interrupted')
    manifest = dest / 'window.json'
    manifest.write_text(json.dumps(meta, indent=2))
    with (dest / 'record.log').open('wb') as log:
        child = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True)
        deadline = time.monotonic() + duration
        try:
            while child.poll() is None:
                if time.monotonic() >= deadline:
                    meta['stop'] = 'duration'
                    break
                if sum(p.stat().st_size for p in bag.glob('*') if p.is_file()) >= LIMIT:
                    meta['stop'] = 'size'
                    break
                if shutil.disk_usage(root).free < RESERVE + GIB:
                    meta['stop'] = 'reserve'
                    break
                time.sleep(.5)
            else:
                meta['stop'] = 'recorder_exited'
        except KeyboardInterrupt:
            pass
        finally:
            stop_recorder(child)
            meta.update(end=utc(), recorder_exit=child.returncode, camera_ready_end=camera_active())
            meta['video_periods'] = camera_periods(meta['start'], meta['end'])
            meta['video_covers_window'] = video_covers(
                meta['video_periods'], meta['start'], meta['end'])
            meta['bag_closed'] = (bag / 'metadata.yaml').is_file()
            manifest.write_text(json.dumps(meta, indent=2))
    print(meta['stop'], meta['start'], meta['end'], flush=True)
    if not meta['video_covers_window']:
        print('Front video unconfirmed. Check Cockpit archive against the UTC window.')
    if not meta['bag_closed'] or meta['stop'] != 'duration' or child.returncode not in (0, 130):
        raise RuntimeError('Incomplete capture, preserve the directory and inspect record.log')
    meta.update(coverage(bag))
    manifest.write_text(json.dumps(meta, indent=2))
    if meta['missing'] or not meta['xyzirt_sample']:
        raise RuntimeError(f"Partial ROS capture, see {manifest}")
    print('ROS topics and XYZIRT sample present. Verify timing and video offline.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--record', metavar='SECONDS', type=int, required=True)
    args = parser.parse_args()
    capture(Path('/ros2_ws/state'), args.record)
