import pytest

from rover_core.mission_command import normalize_mission_command


@pytest.mark.parametrize("message", [[], {"action": ["goto"]}, {"action": "goto", "y": 1},
                                    {"action": "goto", "x": 1, "y": 0, "yaw": "nan"},
                                    {"action": "patrol", "points": "10"}, {"action": "patrol", "points": [[True, 0]]}])
def test_unusable_mission_has_no_command(message):
    assert normalize_mission_command(message) is None


def test_patrol_keeps_original_order_and_station_limit():
    message = {"action": "patrol", "points": [[2, "3"], None, ["5", 7], [8, 9]], "loop": False}
    assert normalize_mission_command(message)["points"] == [[2., 3.], [5., 7.], [8., 9.]]
    assert normalize_mission_command(message, max_patrol_points=3) == {
        "action": "patrol", "points": [[2., 3.], [5., 7.]], "loop": False}


def test_station_and_ros_convert_valid_numeric_strings_and_omitted_heading():
    assert normalize_mission_command({"action": "goto", "x": "1", "y": 3, "yaw": ".5"}) == {
        "action": "goto", "x": 1., "y": 3., "yaw": .5}
    assert normalize_mission_command({"action": "goto", "x": 3, "y": 4}) == {"action": "goto", "x": 3., "y": 4.}
