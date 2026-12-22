from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from rover_lidar.wheel_returns import WheelReturnFilter
from rover_sim.tyre_scan import noisy_ranges, tyre_surface_ranges


def test_scan_casts_the_nearest_wheel_and_preserves_silhouette_misses():
    front = SimpleNamespace(name="front", x=.2, y=0., offset=0.)
    back = SimpleNamespace(name="back", x=.5, y=0., offset=0.)
    # At 80 mm above the axle, a 100 mm cylinder has a 60 mm chord half-length.
    rays = np.array([[1., 0., -1.], [0., 1., 0.], [0., 0., 0.]])
    r = tyre_surface_ranges(rays, (0., 0., .08), [back, front], {}, .1, .02)
    np.testing.assert_allclose(r, [.14, np.inf, np.inf])
    r = tyre_surface_ranges(rays, (0., .021, .08), [front], {}, .1, .02)
    assert not np.isfinite(r).any()
    # At a quarter turn the ray first hits the nearer axle face.
    r = tyre_surface_ranges(rays, (0., 0., .08), [front], {"front": np.pi/2}, .1, .02)
    np.testing.assert_allclose(r, [.18, np.inf, np.inf])


def test_simulated_range_noise_keeps_fresh_self_echoes_in_the_calibrated_envelope():
    src = Path(__file__).resolve().parents[2]
    drive = yaml.safe_load((src / 'rover_drive/config/rover.yaml').read_text(encoding='utf-8'))
    lidar = yaml.safe_load((src / 'rover_lidar/config/lidar.yaml').read_text(encoding='utf-8'))
    sim = yaml.safe_load((src / 'rover_sim/config/sim.yaml').read_text(encoding='utf-8'))
    drive, lidar, sim = (config[node]['ros__parameters'] for config, node in
                        ((drive, 'drive'), (lidar, 'lidar'), (sim, 'sim_world')))
    wheels = [SimpleNamespace(name=name, x=w['x'], y=w['y'], offset=w['offset'])
              for name, w in drive['wheels'].items()]
    bins = round(360 / lidar['angle_resolution_deg'])
    filt = WheelReturnFilter([(w.name, w.x, w.y, w.offset) for w in wheels],
                             drive['wheel_radius'], lidar['tyre_echo_half_width'],
                             lidar['tyre_radius_margin'], lidar['mount_xyz'], (1, 0, 0, 0), bins, 0.,
                             tyre_outer_radius=drive['tyre_outer_radius'],
                             tyre_half_width=drive['tyre_width'] / 2)
    angles = {w.name: 0. for w in wheels}
    filt.update(1., angles)
    tyres = tyre_surface_ranges(filt.rays, filt.origin, wheels, angles,
                               filt.tyre_radius, filt.tyre_half_width)
    world = np.full(bins, 1.)
    limit = min(filt.radius - filt.tyre_radius, filt.half_width - filt.tyre_half_width)
    self_echoes = np.flatnonzero(tyres < world)
    assert len(self_echoes) > 3  # enough rays for a false stop if the filter misses them
    rng = np.random.default_rng(7)
    for _ in range(64):
        ranges = noisy_ranges(world, tyres, rng, sim['lidar_sigma'], limit)
        np.testing.assert_array_equal(filt.mask(ranges, 1., 0.), self_echoes)
    assert not filt.mask(ranges, 1.06, 0.).size  # stale steering still preserves the returns


def test_range_noise_uses_the_nearer_surface_and_keeps_world_noise():
    world = np.array([.20, 1., np.inf, np.inf])
    tyres = np.array([.25, .25, .25, np.inf])
    # A zero tyre noise limit makes the expected source visible in the output.
    rng = np.random.default_rng(7)
    ranges = noisy_ranges(world, tyres, rng, .012, 0.)
    assert ranges[0] != world[0]
    np.testing.assert_array_equal(ranges[1:], [.25, .25, np.inf])
