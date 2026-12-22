import numpy as np
import pytest

from ramp_review import evaluate, ramp_candidate


def profile(h):
    # Synthetic cases, not measured vehicle limits.
    return evaluate(h, spacing=.1, max_grade_deg=10., tolerance=.009, max_step=.045)


def floor(degrees):
    return np.arange(12)[:, None]*.1*np.tan(np.radians(degrees))*np.ones((1, 5))


@pytest.mark.parametrize("angle", [5., 8., 9.5])
def test_same_surface_both_directions(angle):
    h = floor(angle)
    for sample, kind in [(h, "uphill"), (h[::-1], "downhill")]:
        result = profile(sample)
        assert result.kind == kind
        assert abs(result.grade_deg) == pytest.approx(angle)
        assert ramp_candidate([result]*3, kind, localized=True, drop_monitor=True, forbidden=False)


@pytest.mark.parametrize("sign", [-1, 1])
def test_stairs_edges_and_missing_track(sign):
    h = floor(0.)
    h[5:, -1] = sign*.12
    assert profile(h).kind == "step"
    h[:, :] = 0
    h[::3] = sign*.036
    assert profile(h).kind == "uneven"
    h = floor(sign*8.)
    h[7, 0] = np.nan
    assert profile(h).kind == "unknown"
    assert profile(floor(sign*14.)).kind == "steep"


def test_branch_requires_fresh_consistent_observations_and_map_context():
    ok = profile(floor(7.))
    params = dict(localized=True, drop_monitor=True, forbidden=False)
    for key in params:
        assert not ramp_candidate([ok]*3, "uphill", **{**params, key: not params[key]})
    for history in ([ok], [ok, ok, profile(floor(0.))], [ok, ok, profile(floor(-7.))]):
        assert not ramp_candidate(history, "uphill", **params)
