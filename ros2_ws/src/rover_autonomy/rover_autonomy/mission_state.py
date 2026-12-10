"""Shared mission states and the validity of the drive's 5 Hz status."""

import json
import math
import time

ACTIVE = ("GOTO", "PATROL", "EXPLORE", "RETURN")


def drive_deadline(data):
    try:
        status = json.loads(data)
    except ValueError:
        return -math.inf
    if isinstance(status, dict) and status.get("ready") is True and status.get("estop") is False:
        return time.monotonic() + 1.0
    return -math.inf
