import json
from types import SimpleNamespace

import numpy as np

from rover_drive.station_autonomy import AutonomyRelay, encode_grid


def test_codes_and_downsampling():
    data = [-1, 0, 100, 50] * 4                  # 4 x 4
    raw, w, h, res = encode_grid(data, 4, 4, 0.05)
    assert (w, h, res) == (4, 4, 0.05)
    assert list(raw[:4]) == [0, 1, 2, 3]
    big = np.zeros((10, 10), int)
    big[0, 0] = 100
    raw, w, h, res = encode_grid(big.ravel().tolist(), 10, 10, 0.05, max_cells=25)
    assert (w, h) == (5, 5) and abs(res - 0.1) < 1e-9
    assert raw[0] == 2                            # occupied wins inside a block


def test_station_targets_use_the_current_grid_and_patrol_is_all_or_nothing():
    sent = []
    relay = SimpleNamespace(map_info=None, pub_cmd=SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data))))
    def send(action, **fields):
        return AutonomyRelay.handle(relay, {"action": action, **fields})

    assert "waiting for the SLAM map" in send("goto", x=0, y=0)
    assert not sent
    send("cancel")
    assert sent.pop() == {"action": "cancel"}

    relay.map_info = (94, 115, 0.05, -2.0, -3.0)
    assert "outside" in send("goto", x=37.16, y=-54.78)
    for x, y in [(-2.001, 0), (0, -3.001), (-2.0 + 94 * 0.05, 0), (0, -3.0 + 115 * 0.05)]:
        assert "outside" in send("patrol", points=[[0, 0], [x, y]])
    assert not sent

    send("goto", x=-2.0, y=-3.0, yaw=0.5)
    send("patrol", points=[[0, 0], [2.69, 2.74]], loop=False)
    assert sent == [
        {"action": "goto", "x": -2.0, "y": -3.0, "yaw": 0.5},
        {"action": "patrol", "points": [[0.0, 0.0], [2.69, 2.74]], "loop": False},
    ]
