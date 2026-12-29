import base64
from dataclasses import replace
import json

import cv2
import numpy as np

from salus_navigation.live_scene import encode_scene
from salus_navigation.snapshot_renderer import Grid, Polyline, SnapshotScene, Transform2D


def decode(png):
    return cv2.imdecode(np.frombuffer(base64.b64decode(png), np.uint8), cv2.IMREAD_UNCHANGED)


def test_native_grid_and_scan_have_independent_metric_coordinates():
    grid = Grid("odom", .1, (-.1, -.1), 2, 2, (0, 0, -1, 100))
    robot = Transform2D("base", "odom", 0, 0, 0)
    line = Polyline("base", ((0., .5), (3., 0.)), (0, 0, 0), transform=robot)
    scene = SnapshotScene(grid, (0, 0), 2, 128, 32, scan=line, plan=line,
                          mission_path=line, global_costmap=grid)
    first = json.loads(encode_scene(scene, robot, None, retained=True))
    assert first["retained"] and first["overview"]["pose"] is None
    assert first["local"]["width"] == .2
    assert decode(first["local"]["png"])[0, 1].tolist() == [216, 244, 255]
    assert base64.b64decode(first["local"]["hits"])[24] == 1  # PNG IHDR bit depth
    assert np.argwhere(decode(first["local"]["hits"])).tolist() == [[32, 64]]
    assert first["routes"]["local"]["mission"] == [[0, .5], [3, 0]]
    assert "routes" not in json.loads(encode_scene(scene, robot, None, revision=first["revision"]))
    cleared = json.loads(encode_scene(replace(scene, mission_path=None, scan=None),
                                      robot, None, revision=first["revision"]))
    assert not cleared["routes"]["local"]["mission"]
    assert not cleared["local"]["hits"]


def test_absent_transforms_do_not_leak_into_map():
    grid = Grid("map", 1, (0, 0), 4, 2, [0]*8)
    robot = Transform2D("base", "map", 1, 0, .1)
    line = Polyline("other", ((1., 2.), (2., 2.)), (0, 0, 0))
    scene = SnapshotScene(grid, (1, 0), 2, 128, 2, plan=line, scan=line, global_costmap=grid)
    frame = json.loads(encode_scene(scene, robot, robot))
    assert not frame["local"]["hits"] and not frame["local"]["plan"]
    assert decode(frame["overview"]["png"]).shape == (1, 2, 3)
