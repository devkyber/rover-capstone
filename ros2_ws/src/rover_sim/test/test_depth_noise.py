import numpy as np

from rover_sim.depth_noise import StereoNoise


def test_gloss_affects_only_ground_hits_and_strength_depends_on_incidence():
    # Thousands of rays under identical conditions give a reproducible rate
    # comparison independent of any particular stereo noise realization.
    n = 6000
    dz = -np.repeat(np.sin(np.deg2rad([3., 7., 20., 3., 3.])), n)
    directions = np.column_stack((np.sqrt(1 - dz**2), np.zeros_like(dz), dz))
    r = -.105/dz
    r[3*n:4*n] /= 2  # low obstacle in front of the floor
    r[4*n:] = np.inf  # rays through a deep opening
    model = StereoNoise(0, 0, .90, .80, 15., .08)
    z = model.sample(.105, directions, r, np.ones_like(r), .1, 10.,
                     np.random.default_rng(55)).reshape(5, n)
    lost = np.mean(z == 0, axis=1)
    assert lost[0] > lost[1] > .3
    assert lost[2] == lost[3] == 0 and lost[4] == 1
    assert np.any(z[0] > r[0] + 1)     # measured return continues below the floor
    np.testing.assert_allclose(z[3], r[3*n:4*n])


def test_acceptance_uses_optical_min_z_and_range_limit_for_virtual_returns():
    model = StereoNoise(0, 0, 0, 0, 15., .1)
    r = np.array([.45, 1., 12., np.inf])
    dirs = np.tile([1., 0., 0.], (len(r), 1))
    z = model.sample(.105, dirs, r, np.array([1.5, 1., 1., 1.]), .4, 10.,
                     np.random.default_rng(7))
    np.testing.assert_allclose(z, [0., 1., 0., 0.])
