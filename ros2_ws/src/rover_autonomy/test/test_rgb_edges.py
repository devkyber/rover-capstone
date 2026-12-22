import numpy as np

from rover_autonomy.rgb_edges import corroborated_cells


def test_only_measured_geometry_at_color_boundary_can_skip_persistence():
    rgb = np.zeros((12, 20, 3), dtype=np.uint8)
    rgb[:, 10:, 0] = 200  # colour boundary drawn on any surface
    k = [10, 0, 10, 0, 10, 6, 0, 0, 1]
    distortion = [0.0] * 5
    base = np.array([[.81, .015, .06], [.82, .02, .07], [.9, .2, .08]])
    color = np.array([[0, 0, 1], [.01, -.1, 1], [.55, .2, 1]])
    np.testing.assert_allclose(corroborated_cells(base, color, rgb, k, distortion, .05),
                               [[.825, .025]])
    for frame, p in [(rgb * 0, color), (rgb, -color), (rgb, color * 0)]:
        assert not len(corroborated_cells(base, p, frame, k, distortion, .05))
    assert not len(corroborated_cells(base[:1], color[:1], rgb, k, distortion, .05))
    assert not len(corroborated_cells(base[:0], color[:0], rgb, k, distortion, .05))
