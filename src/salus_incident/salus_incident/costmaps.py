"""Private writer-side costmap state. Original bag records remain immutable."""
from dataclasses import dataclass

from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message, serialize_message


FULL_COSTMAPS = ("/local_costmap/costmap", "/global_costmap/costmap")
PATCHES = {topic + "_updates": topic for topic in FULL_COSTMAPS}


@dataclass
class MapBase:
    raw: bytes
    received_ns: int
    pending: bool = False
    grid: OccupancyGrid | None = None
    patches: int = 0

    def apply(self, raw):
        # Deserialize a full grid only if we actually receive a patch.
        try:
            grid = self.grid if self.grid is not None else deserialize_message(self.raw, OccupancyGrid)
            update = deserialize_message(raw, OccupancyGridUpdate)
        except (ValueError, RuntimeError, TypeError):
            return "decode_failed"
        width, height = grid.info.width, grid.info.height
        x, y, w, h = update.x, update.y, update.width, update.height
        if not width or not height or len(grid.data) != width * height:
            return "invalid_base"
        if (x < 0 or y < 0 or not w or not h or x + w > width or y + h > height
                or len(update.data) != w * h):
            return "invalid_bounds"
        if update.header.frame_id and update.header.frame_id != grid.header.frame_id:
            return "frame_mismatch"
        previous, current = grid.header.stamp, update.header.stamp
        # Humble Nav2 can leave the patch stamp unset. Apply those in
        # receive order without erasing the last known source timestamp.
        stamped = current.sec != 0 or current.nanosec != 0
        if stamped and (current.sec, current.nanosec) < (previous.sec, previous.nanosec):
            return "older_patch"
        for row in range(h):
            offset = (y + row) * width + x
            grid.data[offset:offset + w] = update.data[row*w:(row+1)*w]
        if stamped:
            grid.header.stamp = current
        self.grid = grid
        self.patches += 1
        return None

    def payload(self):
        return self.raw if self.grid is None else serialize_message(self.grid)

    def provenance(self):
        return dict(derived=bool(self.patches), full_received_ns=self.received_ns,
                    applied_patches=self.patches)
