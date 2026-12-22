"""Thinned traversal history and sequential reverse targets in continuous odom."""
from dataclasses import dataclass, replace
from math import atan2, ceil, dist, isfinite

from .flip_match import compose, inverse


@dataclass(frozen=True)
class Crumb:
    stamp_ns: int
    odom: tuple
    mapped: tuple | None


def _distance(a, b):
    return dist(a[:2], b[:2])


def _cross_track(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return _distance(p, a)
    u = max(0., min(1., ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return _distance(p, (a[0] + u * dx, a[1] + u * dy))


class Breadcrumbs:
    def __init__(self, spacing=.45, deviation=.04, search_m=1.25, max_gap=.55):
        self.spacing, self.deviation, self.search_m = spacing, deviation, search_m
        self.max_gap = max_gap
        self.points = []
        self.tail = []

    def snapshot(self):
        """Preserve both committed corners and the latest driven suffix."""
        return {key: [[p.stamp_ns, list(p.odom), list(p.mapped) if p.mapped is not None else None]
                      for p in getattr(self, key)] for key in ("points", "tail")}

    def restore(self, record):
        """Restore only an intact same-launch trail; the checkpoint owns launch identity."""
        try:
            restored = {}
            previous = None
            for key in ("points", "tail"):
                restored[key] = []
                for stamp, odom, mapped in record[key]:
                    if (type(stamp) is not int or stamp <= 0
                            or any(len(p) != 3 or not all(isfinite(v) for v in p)
                                   for p in (odom, mapped) if p is not None)
                            or odom is None):
                        return False
                    crumb = Crumb(stamp, tuple(odom), tuple(mapped) if mapped is not None else None)
                    if previous is not None and (stamp <= previous.stamp_ns
                                                or _distance(previous.odom, crumb.odom) > self.max_gap):
                        return False
                    restored[key].append(crumb)
                    previous = crumb
            if restored["tail"] and not restored["points"]:
                return False
        except (KeyError, TypeError, ValueError):
            return False
        self.points, self.tail = restored["points"], restored["tail"]
        return True

    def record(self, stamp, odom, mapped):
        """Keep home, meaningful corners, and a current tip. Retain odom at map fixes."""
        tip = Crumb(stamp, odom, mapped)
        if not self.points:
            self.points.append(tip)
            return
        last = self.tail[-1] if self.tail else self.points[-1]
        if stamp <= last.stamp_ns:
            return
        if _distance(last.odom, odom) > self.max_gap:
            # A reset or tracking gap gives no evidence for the missing segment.
            self.points.clear()
            self.tail.clear()
            return
        if (last.mapped is None) != (mapped is None):
            self._commit_tail()
        if mapped is not None and last.mapped is None:
            self.reanchor(odom, mapped)
        a = self.points[-1]
        frame = "mapped" if mapped is not None and a.mapped is not None else "odom"
        start, end = getattr(a, frame), getattr(tip, frame)
        if (_distance(a.odom, odom) >= self.spacing
                or any(_cross_track(p.odom, a.odom, odom) > self.deviation for p in self.tail)
                or any(_cross_track(getattr(p, frame), start, end) > self.deviation for p in self.tail)):
            self._commit_tail()
        # Coalesce stationary samples without moving the segment start or changing its frame.
        if self.tail and _distance(self.tail[-1].odom, odom) < .01:
            self.tail[-1] = tip
        else:
            self.tail.append(tip)

    def rebase(self, old_odom, old_map, new_odom, new_map, stamp):
        """Move a saved trail into a restarted estimator's odom frame."""
        transform = compose(compose(new_odom, inverse(new_map)), compose(old_map, inverse(old_odom)))
        history = self.points + self.tail
        latest = history[-1].stamp_ns if history else stamp
        offset = stamp - latest - 1
        stamps = [p.stamp_ns + offset for p in history]
        if stamps and stamps[0] <= 0:
            # A simulation clock may restart at zero. Keep ordering; none of
            # these historical stamps can provide the fresh arrival evidence.
            stamps = [1 + (stamp - 2) * i // max(1, len(history) - 1) for i in range(len(history))]
        stamps = iter(stamps)
        for key in ("points", "tail"):
            setattr(self, key, [replace(p, stamp_ns=next(stamps),
                                       odom=compose(transform, p.odom)) for p in getattr(self, key)])

    def _commit_tail(self):
        if self.tail:
            self.points.append(self.tail[-1])
            self.tail.clear()

    def reanchor(self, odom, mapped):
        """Attach the unlocalized suffix to a fresh fit; older map fixes stay put."""
        transform = compose(mapped, inverse(odom))
        for i in range(len(self.points) - 1, -1, -1):
            crumb = self.points[i]
            if crumb.mapped is not None:
                break
            self.points[i] = replace(crumb, mapped=compose(transform, crumb.odom))

    def begin(self):
        self._commit_tail()
        return len(self.points) - 1

    def recent_cursor(self, cursor, odom):
        """Advance through recent crumbs without snapping to an older lap."""
        oldest = cursor
        length = 0.
        while oldest > 0 and length < self.search_m:
            length += _distance(self.points[oldest].odom, self.points[oldest - 1].odom)
            oldest -= 1
        return min(range(cursor, oldest - 1, -1), key=lambda i: _distance(self.points[i].odom, odom))

    def reverse_path(self, cursor):
        """One continuous odom path, newest to oldest, with controller-ready headings."""
        path = []
        for i in range(cursor, 0, -1):
            a, b = (self.points[j].odom for j in (i, i - 1))
            length = _distance(a, b)
            if length < .001:
                continue
            yaw = atan2(b[1] - a[1], b[0] - a[0])
            steps = ceil(length / .15)
            # Interpolate the endpoints directly: points stay exactly on the
            # driven segment (cos/sin of the heading would add rounding).
            path.extend((a[0] + step / steps * (b[0] - a[0]),
                         a[1] + step / steps * (b[1] - a[1]), yaw) for step in range(steps))
        return [*path, self.points[0].odom]

    def resume_at(self, cursor, stamp, odom, mapped):
        del self.points[cursor + 1:]
        self.reanchor(odom, mapped)
        self.record(stamp, odom, mapped)


class InvertedReturn:
    """Latch a return on poor evidence, then require sustained recovery."""
    def __init__(self, recovery_s=1.0):
        self.recovery_s = recovery_s
        self.good_since = None

    def step(self, now, inverted, healthy, deadline, returning):
        if not returning:
            self.good_since = None
            return "retrace" if inverted and not healthy and now >= deadline else "continue"
        if not healthy:
            self.good_since = None
            return "retrace"
        if self.good_since is None:
            self.good_since = now
        return "resume" if now - self.good_since >= self.recovery_s else "retrace"
