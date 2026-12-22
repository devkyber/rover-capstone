"""Repeatable occlusion for the inverted LiDAR scenario."""
import numpy as np


def occlude_inverted_scan(ranges, *, enabled, inverted, airborne):
    if not enabled or not inverted or airborne:
        return ranges
    # Keep nearby obstacles visible and allow one sparse set of longer rays
    # through. NaN tells the costmap that occluded bearings give no evidence.
    keep = (np.arange(len(ranges)) % 16 == 0) | (ranges <= .65)
    return np.where(keep, ranges, np.nan)
