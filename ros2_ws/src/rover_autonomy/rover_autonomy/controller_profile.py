"""Omni MPPI launch parameters and routing into the steering limiter."""
import os


def smoother_input_topic(axis_motion):
    return "cmd_vel/axis_requested" if axis_motion else "cmd_vel/smoother_requested"


def controller_profile(config_dir, wheels):
    """Return the parameter overlays and whether to project before smoothing."""
    # Price yaw during travel and leave shallow detours to the lateral samples.
    # A wider path-angle dead zone retains the forward camera bias on large
    # turns. GoalAngleCritic still scores the terminal heading.
    mppi = {
        "FollowPath.wz_std": 0.10,
        "FollowPath.wz_max": 0.35,
        "FollowPath.PathAngleCritic.max_angle_to_furthest": 1.0,
        "FollowPath.TwirlingCritic.cost_weight": 10.0,
    }
    if not wheels:
        return [mppi], False

    # Each wheel row comes from rover_drive.configured_steering_limits.
    critic = "FollowPath.SwerveSteerCritic."
    # A diagonal in a steering gap can alternate between forward and lateral
    # after projection. Prefer samples the wheels can already point along.
    mppi[critic + "infeasible_weight"] = 3.0
    mppi.update({critic + key: [float(w[index]) for w in wheels]
                 for index, key in ((1, "wheel_x"), (2, "wheel_y"),
                                    (4, "steer_min"), (5, "steer_max"))})
    return [os.path.join(config_dir, "limited_mppi.yaml"), mppi], True
