import numpy as np

from rover_autonomy.depth_filter import DepthConfig, qualified_protrusions
from rover_autonomy.drop_tracker import drop_geometry


def test_overlapping_surface_heights_cannot_prove_a_step():
    cfg = DepthConfig()
    xy = np.column_stack((np.linspace(.003, .045, 8), np.linspace(.002, .046, 8)))
    # A reflective patch returns both nominal and apparently elevated samples.
    # Its high samples alone would suggest a 2 cm step. There is no measured
    # face and the height interval overlaps that of the adjacent ground.
    measured = np.array([-.003, -.002, .002, .004, .012, .018, .023, .029])
    heights = np.r_[np.zeros(16), measured]
    pts = np.column_stack((np.vstack([xy+[x, 0] for x in (.55, .60, .65)]), heights-.10))
    assert not len(qualified_protrusions(pts, heights, heights > cfg.floor_band,
                                         np.array([.21, 0, .005]), cfg))


def test_an_isolated_stereo_streak_cannot_supply_a_lip():
    cfg = DepthConfig()
    def lips(bearings, lower_surface=True):
        floor, crossing, points, depths = [], [], [], []
        for angle in np.deg2rad(bearings):
            ray = np.array([np.cos(angle), np.sin(angle)])
            floor.extend(np.array([.50, .52, .58, .60])[:, None] * ray)
            # Same vertical far face on each bearing, with enough elevations
            # and upper-floor observations to pass the radial checks alone.
            depression = np.linspace(.01, .21, 200)
            points.extend(np.tile(2.2*ray, (len(depression), 1)))
            crossing.extend((2.2*.105/(.105+depression))[:, None] * ray)
            depths.extend(depression)
            if lower_surface:
                lower = np.arange(1.45, 1.95, .025)
                depths.extend([.12]*len(lower))
                points.extend(lower[:, None]*ray)
                crossing.extend((lower*.105/.225)[:, None]*ray)
        upper = np.column_stack((floor, np.zeros(len(floor))))
        return drop_geometry(upper, np.array(crossing), np.array(points), np.array(depths), np.zeros(3), cfg)

    assert not len(lips([2.0])[0])
    assert len(lips([2.0, 6.0])[0])
    lip, caution = lips([2.0, 6.0], lower_surface=False)
    assert not len(lip) and len(caution)


def test_a_voxel_boundary_can_split_the_measured_top_of_a_one_centimetre_sill():
    origin = np.array([.21, 0, .005])
    cfg = DepthConfig(climbable_height=0.0)
    floor = [[x, y, -.10] for x in (.56, .61) for y in (.01, .02, .03)]
    edge = [[.66, .03, -.09], [.66, .04, -.09]]
    adjacent = [[.66, .06, -.09], [.66, .07, -.09], [.66, .08, -.09]]

    def marked(samples):
        points = np.array(samples)
        heights = points[:, 2] + cfg.base_height
        return qualified_protrusions(points, heights, heights > cfg.floor_band, origin, cfg)

    assert not len(marked(floor + edge))
    assert np.all(np.isin(np.array(edge)[:, 1], marked(floor + edge + adjacent)[:, 1]))
