import math
from types import SimpleNamespace

import numpy as np
import pytest

from rover_autonomy.flip_match import compose, inverse
from rover_autonomy.breadcrumbs import Breadcrumbs
from rover_autonomy.mission_home import HomeStore, carry_pose, register


@pytest.fixture
def parking_site():
    # An asymmetric corner gives the laser support in translation and heading.
    grid = np.zeros((140, 180), np.int8)
    grid[20:120, 20] = grid[20:120, 160] = 100
    grid[20, 20:161] = grid[119, 20:161] = 100
    grid[85:120, 75] = grid[85, 20:76] = 100
    resolution = .05
    origin = (-1.6, 2., -.28)
    anchor = (4.0, 3.1, .63)
    laser = (.12, -.03, .02)
    home = compose(origin, (1.7, 1.8, 0.))

    def scan_from(offset):
        sensor = compose(compose(anchor, offset), laser)
        bearings = np.linspace(-math.pi, math.pi, 720, endpoint=False)
        angles = bearings + sensor[2]
        rays = np.array([np.cos(angles), np.sin(angles)])
        distances = np.arange(.1, 8., .01)
        cells = ((np.array(sensor[:2])[:, None, None] + rays[:, :, None] * distances) / resolution).astype(int)
        i, j = cells
        hits = grid[j.clip(0, grid.shape[0]-1), i.clip(0, grid.shape[1]-1)] == 100
        ranges = np.where(hits.any(axis=1), distances[hits.argmax(axis=1)], np.inf)
        return SimpleNamespace(ranges=ranges, angle_min=bearings[0], angle_increment=bearings[1] - bearings[0],
                               range_min=.1, range_max=8.)

    return SimpleNamespace(grid=grid, resolution=resolution, origin=origin, home=home,
                           anchor=compose(origin, anchor), laser=laser, scan_from=scan_from)


def prepare(store, site):
    return store.prepare(site.home, site.anchor, site.grid, site.resolution, site.origin,
                         site.laser, site.scan_from((0., 0., 0.)))


def write_graph(snapshot):
    snapshot.file(".posegraph").write_bytes(b"test pose graph")
    snapshot.file(".data").write_bytes(b"test SLAM dataset")


def test_restart_uses_the_parking_seed_and_keeps_a_distant_home(tmp_path, parking_site):
    site = parking_site
    frames = ("map", "odom", "base_link")
    store = HomeStore(tmp_path, "boot-a", frames)
    snapshot = prepare(store, site)
    assert snapshot is not None
    assert store.load() is None
    write_graph(snapshot)
    store.commit(snapshot)

    saved = HomeStore(tmp_path, "boot-a", frames).load()
    offset = (.09, -.07, .08)
    actual = compose(site.anchor, offset)
    recovered = register(saved, site.laser, site.scan_from(offset))
    assert recovered == pytest.approx(actual, abs=.05)
    assert saved.home == site.home
    assert math.dist(saved.home[:2], recovered[:2]) > 2.

    new_odom = (.02, -.03, -.1)
    travel = (.04, .02, .03)
    carried = carry_pose(recovered, new_odom, compose(new_odom, travel))
    assert carried == pytest.approx(compose(recovered, travel))


def test_movement_beyond_the_window_and_missing_wall_returns_reject_restore(tmp_path, parking_site):
    site = parking_site
    snapshot = prepare(HomeStore(tmp_path, "boot-a", ("map", "odom", "base_link")), site)
    assert snapshot is not None
    assert register(snapshot, site.laser, site.scan_from((.65, .35, .4))) is None
    sparse = site.scan_from((0., 0., 0.))
    sparse.ranges[:] = np.inf
    assert register(snapshot, site.laser, sparse) is None


def test_interrupted_write_leaves_the_complete_generation(tmp_path, parking_site):
    store = HomeStore(tmp_path, "boot-a", ("map", "odom", "base_link"))
    first = prepare(store, parking_site)
    write_graph(first)
    store.commit(first)
    second = prepare(store, parking_site)
    second.file(".posegraph").write_bytes(b"incomplete generation")
    with pytest.raises(OSError):
        store.commit(second)
    assert store.load() == first

    third = prepare(store, parking_site)
    write_graph(third)
    store.commit(third)
    assert store.load() == third
    assert not first.file(".data").exists()


@pytest.mark.parametrize("change", ["wrong_frames", "truncated_graph", "set_home"])
def test_invalid_session_records_are_rejected(tmp_path, parking_site, change):
    frames = ("map", "odom", "base_link")
    store = HomeStore(tmp_path, "boot-a", frames)
    snapshot = prepare(store, parking_site)
    write_graph(snapshot)
    store.commit(snapshot)
    if change == "wrong_frames":
        store = HomeStore(tmp_path, "boot-a", ("map", "odom", "other_base"))
    elif change == "truncated_graph":
        snapshot.file(".posegraph").write_bytes(b"truncated")
    else:
        store.invalidate()
    with pytest.raises(ValueError, match="snapshot"):
        store.load()


def test_prior_boot_manifest_expires_and_can_be_replaced(tmp_path, parking_site):
    frames = ("map", "odom", "base_link")
    store = HomeStore(tmp_path, "boot-a", frames)
    old = prepare(store, parking_site)
    write_graph(old)
    store.commit(old)
    store = HomeStore(tmp_path, "boot-b", frames)
    assert store.load() is None
    current = prepare(store, parking_site)
    write_graph(current)
    store.commit(current)
    assert store.load() == current


def test_failed_corridor_fit_still_saves_original_home_before_retry(tmp_path):
    # Parallel walls 1.4 m apart cannot locate the rover along the corridor.
    grid = np.zeros((70, 240), np.int8)
    grid[20, :] = grid[48, :] = 100
    home, anchor = (.5, 1.7, 0.), (2., 1.7, 0.)
    bearings = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    rays = np.array([np.cos(bearings), np.sin(bearings)])
    distances = np.arange(.1, 8., .01)
    i, j = ((np.array(anchor[:2])[:, None, None] + rays[:, :, None] * distances) / .05).astype(int)
    inside = (i >= 0) & (i < grid.shape[1]) & (j >= 0) & (j < grid.shape[0])
    hits = inside & (grid[j.clip(0, 69), i.clip(0, 239)] == 100)
    scan = SimpleNamespace(ranges=np.where(hits.any(axis=1), distances[hits.argmax(axis=1)], np.inf),
                           angle_min=bearings[0], angle_increment=bearings[1] - bearings[0],
                           range_min=.1, range_max=8.)
    store = HomeStore(tmp_path, "boot-a", ("map", "odom", "base_link"))
    saved = store.prepare(home, anchor, grid, .05, (0., 0., 0.), (0., 0., 0.), scan)
    assert saved is not None and register(saved, (0., 0., 0.), scan) is None
    write_graph(saved)
    store.commit(saved)
    restarted = HomeStore(tmp_path, "boot-a", ("map", "odom", "base_link")).load()
    assert restarted.home == home and math.dist(restarted.home[:2], anchor[:2]) == 1.5
    assert register(restarted, (0., 0., 0.), scan) is None
    assert store.load().home == home  # Another failed fit never alters the record.


def test_latest_trail_restores_between_graph_saves_and_rebases_both_frames(tmp_path, parking_site):
    site = parking_site
    store = HomeStore(tmp_path, "boot-a", ("map", "odom", "base_link"))
    snapshot = prepare(store, site)
    write_graph(snapshot)
    store.commit(snapshot)
    trail = Breadcrumbs()
    for i in range(31):
        old_odom = (1. + .04 * i, 2., .2)
        mapped = compose(site.home, (.04 * i, 0., .2))
        trail.record(1_000_000_000 + i * 100_000_000, old_odom, mapped)
    store.save_trail(snapshot, mapped, old_odom, trail.snapshot(), True)
    loaded = store.load()
    assert loaded.home == site.home
    assert loaded.stationary and loaded.breadcrumbs == trail.snapshot()
    restored = Breadcrumbs()
    assert restored.restore(loaded.breadcrumbs)
    current_odom = (-.03, .02, -.6)
    current_map = compose(mapped, (.05, -.03, .04))
    restored.rebase(loaded.odom, loaded.anchor, current_odom, current_map, 10_000_000_000)
    transform = compose(compose(current_odom, inverse(current_map)), compose(mapped, inverse(old_odom)))
    assert restored.points[0].odom == pytest.approx(compose(transform, trail.points[0].odom))
    assert restored.points[0].mapped == trail.points[0].mapped
    assert (restored.tail or restored.points)[-1].stamp_ns < 10_000_000_000
    restored.record(10_000_000_000, current_odom, current_map)
    assert restored.points


def test_previous_generation_trail_cannot_attach_to_a_new_map(tmp_path, parking_site):
    store = HomeStore(tmp_path, "boot-a", ("map", "odom", "base_link"))
    first = prepare(store, parking_site)
    write_graph(first)
    store.commit(first)
    store.save_trail(first, first.anchor, (2., 0., 0.), {"points": [], "tail": []}, True)
    second = prepare(store, parking_site)
    write_graph(second)
    store.commit(second)
    assert store.load().odom is None
