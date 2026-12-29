"""Nav Live v1. Encode native grids, independent overlays and metric geometry."""

import base64
import hashlib
import json
import math

import cv2
import numpy as np

from .snapshot_renderer import (
    Grid, SnapshotScene, Transform2D, _grid_array, _identity_or, _occupancy_to_color,
)


def _png(image):
    params = [cv2.IMWRITE_PNG_COMPRESSION, 6]
    if image.ndim == 2:
        params.extend([cv2.IMWRITE_PNG_BILEVEL, 1])
    ok, buf = cv2.imencode(".png", image, params)
    if not ok:
        raise ValueError("PNG encoding failed")
    return base64.b64encode(buf).decode("ascii")


def _points(points, transform, simplify=False):
    if not points or transform is None:
        return []
    if simplify and len(points) > 2:
        # Diagnostic paths only. Never simplify zone boundaries or measured hits.
        points = cv2.approxPolyDP(np.asarray(points, np.float32), .025, False).reshape(-1, 2)
    return [[round(float(x), 3), round(float(y), 3)]
            for x, y in (transform.apply(point) for point in points)]


def _line(line, frame, simplify=False):
    if line is None:
        return []
    return _points(line.points, _identity_or(line.transform, line.frame_id, frame), simplify)


def _map(grid: Grid, limit, pose, plan, keepouts):
    # Take a bounded view before colour conversion, even on 3000 x 3000 maps.
    pixels = _grid_array(grid)
    if pixels is None:
        raise ValueError("invalid costmap")
    height, width = pixels.shape
    if max(width, height) > limit:
        # Sample at cell centres, not upper left edges.
        scale = limit / max(width, height)
        cols = max(1, round(width * scale))
        rows = max(1, round(height * scale))
        pixels = pixels[np.ix_(((np.arange(rows) + .5) * height / rows).astype(int),
                               ((np.arange(cols) + .5) * width / cols).astype(int))]
    zones = []
    for poly in keepouts:
        tf = _identity_or(poly.transform, poly.frame_id, grid.frame_id)
        if tf:
            zones.append([_points(ring, tf) for ring in (poly.outer, *poly.holes)])
    return dict(frame=grid.frame_id, origin=grid.origin,
                width=width * grid.resolution, height=height * grid.resolution,
                png=_png(_occupancy_to_color(pixels)), keepouts=zones,
                pose=[pose.x, pose.y, pose.yaw] if pose else None,
                plan=_line(plan, grid.frame_id, True))


def _hits(scene):
    line = scene.scan
    if line is None or not line.points:
        return ""
    tf = _identity_or(line.transform, line.frame_id, scene.local_costmap.frame_id)
    if not tf:
        return ""
    # Independent 1-bit mask. A busy scan stays small and needs no JSON per hit.
    size = scene.size_px
    x, y = np.asarray(line.points, np.float64).T
    c, s = math.cos(tf.yaw), math.sin(tf.yaw)
    u = (c*x - s*y + tf.x - scene.center_xy[0]) / scene.extent_m + .5
    v = .5 - (s*x + c*y + tf.y - scene.center_xy[1]) / scene.extent_m
    valid = (u >= 0) & (u < 1) & (v >= 0) & (v < 1)
    if not valid.any():
        return ""
    mask = np.zeros((size, size), np.uint8)
    mask[(v[valid]*size).astype(int), (u[valid]*size).astype(int)] = 255
    return _png(mask)


def encode_scene(scene: SnapshotScene, robot: Transform2D, global_pose, *,
                 revision="", ages=None, diagnostic=None, retained=False, stamp_ms=0):
    frame = scene.local_costmap.frame_id
    local = _map(scene.local_costmap, scene.size_px, robot, scene.plan, scene.vector_keepouts)
    local.update(footprint=_line(scene.footprint, frame), stop=_line(scene.stop_zone, frame),
                 polygons=[dict(points=_line(p, frame), closed=p.closed)
                           for p in scene.collision_polygons], hits=_hits(scene))
    routes = dict(local=dict(mission=_line(scene.mission_path, frame, True),
                             chunk=_line(scene.active_chunk_path, frame, True)))
    overview = None
    if scene.global_costmap is not None and scene.global_inset_px:
        overview = _map(scene.global_costmap, scene.global_inset_px, global_pose,
                        scene.global_plan, scene.global_vector_keepouts)
        target = scene.global_costmap.frame_id
        routes["global"] = dict(mission=_line(scene.global_mission_path, target, True),
                                chunk=_line(scene.global_active_chunk_path, target, True))
    key = hashlib.blake2s(json.dumps(routes, allow_nan=False).encode(), digest_size=12).hexdigest()
    result = dict(version=1, local=local, overview=overview, extent=scene.extent_m,
                  revision=key, ages=ages or {}, diagnostic=diagnostic, retained=retained,
                  stamp_ms=stamp_ms)
    if revision != key:
        result["routes"] = routes
    return json.dumps(result, separators=(",", ":"), allow_nan=False)
