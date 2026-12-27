"""Characterize cross-topic evidence without requiring ROS."""

from gaps import gaps


def test_excludes_boundaries_and_counts_each_source_stamp_once():
    ms = 1_000_000
    local = [i * ms for i in (100, 200, 200, 401)]
    relay = [i * ms for i in (200, 220, 220, 270, 401)]
    tf = [i * ms for i in (270, 230, 402)]
    assert list(gaps(local, relay, tf)) == [{
        "start_ns": 200 * ms, "end_ns": 401 * ms, "gap_ms": 201,
        "relay_stamps": 2, "tf_stamps": 2, "distinct_intermediate_stamps": 3,
    }]


def test_does_not_bridge_segments_or_require_witnesses():
    assert not list(gaps([1], [2], [3]))
    gap, = gaps([1, 100_000_002], [], [])
    assert gap["distinct_intermediate_stamps"] == 0


def test_segment_keeps_only_the_local_ekf_transform(tmp_path):
    import sqlite3
    import pytest
    pytest.importorskip("rclpy")
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    from tf2_msgs.msg import TFMessage
    from gaps import read_segment

    path = tmp_path / "closed bag.db3"
    db = sqlite3.connect(path)
    try:
        db.executescript("""
            CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);
            CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);
            INSERT INTO topics VALUES (1, '/odometry/local', 'nav_msgs/msg/Odometry', 'cdr');
            INSERT INTO topics VALUES (2, '/tf', 'tf2_msgs/msg/TFMessage', 'cdr');
        """)
        for second in (1, 4):
            msg = Odometry()
            msg.header.stamp.sec = second
            db.execute("INSERT INTO messages VALUES(NULL,1,?,?)", (second, serialize_message(msg)))
        transforms = []
        for second, parent, child in [(2, "map", "odom"), (3, "odom", "base_footprint")]:
            item = TransformStamped(child_frame_id=child)
            item.header.frame_id = parent
            item.header.stamp.sec = second
            transforms.append(item)
        data = serialize_message(TFMessage(transforms=transforms))
        db.execute("INSERT INTO messages VALUES(NULL,2,2,?)", (data,))
        db.commit()
    finally:
        db.close()
    segment = read_segment(path)
    assert segment["samples"]["/tf"] == 1
    assert segment["gaps"][0]["distinct_intermediate_stamps"] == 1
