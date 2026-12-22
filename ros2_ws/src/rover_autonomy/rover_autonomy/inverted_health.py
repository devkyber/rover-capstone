"""Local scan evidence and post-landing localization health, without ROS."""
from dataclasses import dataclass
from math import cos, isfinite, sin


@dataclass(frozen=True)
class InvertedLimits:
    min_valid_fraction: float = 0.25
    max_floor_fraction: float = 0.35
    min_median_range_m: float = 0.40
    floor_tolerance_m: float = 0.02
    floor_range_tolerance_m: float = 0.04
    floor_range_tolerance_fraction: float = 0.012
    fit_max_age_s: float = 3.0


def scan_quality(ranges, angle_min, increment, minimum, maximum, height, vertical,
                 bearing_offset=0., bearing_sign=1, limits=InvertedLimits()):
    """Fractions over all bins (valid) and over valid returns (floor)."""
    distances = []
    floor_hits = 0
    # A fixed height band alone would label most shallow wall rays as floor
    # returns when the inverted sensor sits almost flush with the floor.
    floor_band = min(limits.floor_tolerance_m, .4 * max(0., height))
    for i, distance in enumerate(ranges):
        if not isfinite(distance) or not minimum <= distance < maximum:
            continue
        distances.append(distance)
        angle = bearing_offset + bearing_sign * (angle_min + i * increment)
        dz = vertical[0] * cos(angle) + vertical[1] * sin(angle)
        # At grazing angles the height test alone can cover metres of range.
        # Require agreement along the beam as well as normal to the floor.
        range_band = limits.floor_range_tolerance_m + limits.floor_range_tolerance_fraction * distance
        if height > 0 and dz < -1e-6 and abs(height + distance * dz) <= min(floor_band, -dz*range_band):
            floor_hits += 1
    distances.sort()
    return {
        "valid_fraction": len(distances) / max(1, len(ranges)),
        "floor_fraction": floor_hits / len(distances) if distances else None,
        "range_p10_m": distances[int(.10 * (len(distances) - 1))] if distances else None,
        "range_p50_m": distances[int(.50 * (len(distances) - 1))] if distances else None,
        "range_p90_m": distances[int(.90 * (len(distances) - 1))] if distances else None,
        "laser_height_m": height,
    }


def inverted_report(episode, now, quality, match, health, last_native_stamp,
                    limits=InvertedLimits(), near_fit=False, *, verified=None):
    """A rebroadcast map TF alone gives no evidence of a successful fit."""
    result = {"landing_stamp_ns": episode, "b5_match_score": match[1] if match else None,
              "scan_quality": quality, "state": "poor", "reason": "inverted_scan_missing"}
    result["map_verification_score"] = verified[1] if verified else None
    fits = [fit for fit in (match, verified) if fit and episode <= fit[0]
            and 0 <= now - fit[0] * 1e-9 <= limits.fit_max_age_s]
    latest = max(fits, default=None, key=lambda fit: fit[0])
    suspect = {"scan_match_covariance", "map_odom_jump"}.intersection(health.get("reasons", ()))
    if quality is None:
        return result
    if quality["valid_fraction"] < limits.min_valid_fraction:
        result["reason"] = "inverted_sparse_returns"
    elif quality["floor_fraction"] is not None and quality["floor_fraction"] >= limits.max_floor_fraction:
        result["reason"] = "inverted_floor_returns"
    elif quality["range_p50_m"] is None or quality["range_p50_m"] < limits.min_median_range_m:
        result["reason"] = "inverted_short_range"
    elif health["map_odom_age_s"] is None or health["map_odom_age_s"] >= limits.fit_max_age_s:
        result["reason"] = "inverted_map_transform_missing"
    elif (last_native_stamp >= episode and 0 <= now - last_native_stamp * 1e-9 <= limits.fit_max_age_s
          and (latest is None or last_native_stamp >= latest[0]) and health["covariance_fresh"] and not suspect):
        result.update(state="ok", reason="inverted_slam_fit")
    elif latest is verified and verified is not None and not suspect:
        result.update(state="ok", reason="inverted_map_verified")
    elif match in fits and latest is match:
        result.update(state="ok", reason="inverted_b5_match")
    elif near_fit and not suspect:
        result.update(state="ok", reason="inverted_still_near_fit")
    else:
        result["reason"] = "inverted_no_fresh_fit"
    return result
