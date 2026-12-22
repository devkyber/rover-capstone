"""Session HOME snapshots and bounded registration against the saved map."""
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import uuid

import numpy as np

from .flip_match import compose, inverse, match_scan, scan_points
from .mission_recovery import save as save_record


SAVE_RETRY_S = 30.
RESTORE_S = 12.
MAX_SHIFT_M = .20
MAX_TURN_RAD = math.radians(10.)
FIT_SHIFT_M = .10
FIT_TURN_RAD = math.radians(5.)
PARKED_SHIFT_M = .03
PARKED_TURN_RAD = math.radians(3.)
MATCH_RANGE_M = 10.  # bound the restart matcher even for a long-range scan
_FILES = (".posegraph", ".data", ".npy")


def near(a, b, metres, radians):
    return (math.dist(a[:2], b[:2]) <= metres
            and abs(math.remainder(a[2] - b[2], math.tau)) <= radians)


def carry_pose(mapped, from_odom, to_odom):
    """Advance a map pose using relative motion in the current odom frame."""
    return compose(mapped, compose(inverse(from_odom), to_odom))


def boot_id():
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return None


def _pose(values):
    if len(values) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
        raise ValueError("invalid saved pose")
    return tuple(values)


@dataclass(frozen=True)
class Snapshot:
    prefix: Path
    home: tuple
    anchor: tuple  # base in the saved map, at the parking location
    origin: tuple
    resolution: float
    extent: tuple
    odom: tuple | None = None
    breadcrumbs: dict | None = None
    stationary: bool = False

    def file(self, suffix):
        return self.prefix.with_suffix(suffix)


class HomeStore:
    def __init__(self, folder, boot, frames):
        self.folder = Path(folder).absolute()
        self.manifest = self.folder / "session.json"
        self.live = self.folder / "trail.json"
        self.boot, self.frames = boot, list(frames)

    def _read(self):
        try:
            return json.loads(self.manifest.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None

    def _prefix(self, record):
        generation = record["generation"]
        if uuid.UUID(hex=generation).hex != generation:
            raise ValueError("invalid snapshot name")
        return self.folder / generation

    def load(self):
        try:
            record = self._read()
            if record is None:
                return None
            # A hardware reboot ends this odometry session. An expired record
            # must behave like an absent one, rather than queue missions forever.
            if self.boot and record["boot"] != self.boot:
                return None
            if (record["version"] != 1 or not self.boot
                    or record["frames"] != self.frames or record.get("discarded")):
                raise ValueError("snapshot is outside this session")
            snapshot = Snapshot(self._prefix(record), _pose(record["home"]), _pose(record["anchor"]),
                                _pose(record["origin"]), record["resolution"], tuple(record["extent"]),
                                _pose(record["odom"]) if record.get("odom") else None,
                                record.get("breadcrumbs"), record.get("stationary") is True)
            if not .01 <= snapshot.resolution <= .10 or len(snapshot.extent) != 4:
                raise ValueError("invalid saved map geometry")
            if any(not size or snapshot.file(suffix).stat().st_size != size
                   for suffix, size in zip(_FILES, record["sizes"], strict=True)):
                raise ValueError("incomplete map snapshot")
            # The small trail record advances independently of graph serialization.
            # A torn/new-generation write cannot attach another map's odometry.
            try:
                live = json.loads(self.live.read_text(encoding="utf-8"))
                if live["generation"] == snapshot.prefix.name and _pose(live["home"]) == snapshot.home:
                    snapshot = replace(snapshot, anchor=_pose(live["anchor"]), odom=_pose(live["odom"]),
                                       breadcrumbs=live["breadcrumbs"], stationary=live["stationary"] is True)
            except FileNotFoundError:
                pass
            return snapshot
        except (OSError, KeyError, TypeError, AttributeError, OverflowError, ValueError) as exc:
            raise ValueError("saved HOME snapshot is unavailable or invalid") from exc

    def save_trail(self, snapshot, anchor, odom, breadcrumbs, stationary):
        save_record(self.live, dict(generation=snapshot.prefix.name, home=snapshot.home,
                                   anchor=anchor, odom=odom, breadcrumbs=breadcrumbs, stationary=stationary))

    def invalidate(self):
        """Prevent a later restart from resurrecting an explicitly replaced HOME."""
        try:
            record = self._read()
        except ValueError:
            return  # A malformed manifest already fails load().
        if isinstance(record, dict) and not record.get("discarded"):
            save_record(self.manifest, dict(record, discarded=True))

    def prepare(self, home, anchor, grid, resolution, origin, laser, scan,
                odom=None, breadcrumbs=None, stationary=False):
        # Keep only the parking neighborhood for the independent restart fit.
        # Karto's separate graph and dataset retain the full navigation map.
        if not .01 <= resolution <= .10:
            return None
        x, y, _ = compose(inverse(origin), anchor)
        radius = math.ceil((MATCH_RANGE_M + math.hypot(*laser[:2]) + 1.) / resolution)
        col, row = math.floor(x / resolution), math.floor(y / resolution)
        left, right = max(0, col - radius), min(grid.shape[1], col + radius + 1)
        bottom, top = max(0, row - radius), min(grid.shape[0], row + radius + 1)
        if not (left <= col < right and bottom <= row < top):
            return None
        cropped = grid[bottom:top, left:right]
        cropped_origin = compose(origin, (left * resolution, bottom * resolution, 0.))
        # Persist HOME and its graph even when corridor geometry cannot support
        # an independent fit. Registration is retried during restore; failing
        # it must never leave a restart free to choose a different HOME.
        self.folder.mkdir(parents=True, exist_ok=True)
        snapshot = Snapshot(self.folder / uuid.uuid4().hex, home, anchor, cropped_origin,
                            resolution, (*grid.shape, *origin[:2]), odom, breadcrumbs, stationary)
        try:
            np.save(snapshot.file(".npy"), cropped, allow_pickle=False)
        except OSError:
            self.discard(snapshot)
            raise
        return snapshot

    def commit(self, snapshot):
        try:
            sizes = [snapshot.file(ext).stat().st_size for ext in _FILES]
            if not all(sizes):
                raise ValueError("SLAM snapshot files are empty")
            try:
                record = self._read()
                previous = self._prefix(record) if record else None
            except (TypeError, KeyError, AttributeError, ValueError):
                previous = None
            save_record(self.manifest, dict(version=1, boot=self.boot, frames=self.frames,
                                           generation=snapshot.prefix.name, home=snapshot.home,
                                           anchor=snapshot.anchor, origin=snapshot.origin,
                                           resolution=snapshot.resolution, extent=snapshot.extent, sizes=sizes,
                                           odom=snapshot.odom, breadcrumbs=snapshot.breadcrumbs,
                                           stationary=snapshot.stationary))
        except (OSError, ValueError):
            self.discard(snapshot)
            raise
        if previous is not None and previous != snapshot.prefix:
            self._remove(previous)
        return snapshot

    def discard(self, snapshot):
        self._remove(snapshot.prefix)

    @staticmethod
    def _remove(prefix):
        for ext in _FILES:
            try:
                prefix.with_suffix(ext).unlink(missing_ok=True)
            except OSError:
                pass


def match_base(grid, resolution, origin, anchor, laser, scan, metres, radians):
    points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                         scan.range_min, min(scan.range_max, MATCH_RANGE_M))
    prior = compose(anchor, laser)
    match = match_scan(grid, resolution, origin, points, prior)
    if match is not None:
        base = compose(match.pose, inverse(laser))
        if near(base, anchor, metres, radians):
            return base
    return None


def register(snapshot, laser, scan):
    grid = np.load(snapshot.file(".npy"), allow_pickle=False, mmap_mode="r")
    if grid.ndim != 2 or grid.dtype != np.int8 or grid.size > 1_000_000:
        raise ValueError("invalid saved occupancy grid")
    return match_base(grid, snapshot.resolution, snapshot.origin, snapshot.anchor, laser, scan,
                      MAX_SHIFT_M, MAX_TURN_RAD)
