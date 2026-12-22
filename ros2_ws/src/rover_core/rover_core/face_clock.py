"""Face evidence uses the host steady clock, in the current boot epoch.

ROS /clock and wall time never participate in face arbitration. A retained
report keeps its original event stamp. Remote clicks synchronize to this
clock over Station ping/pong; see docs/04 for the synchronization limit.
"""
from pathlib import Path
from functools import lru_cache


@lru_cache(maxsize=1)
def clock_epoch():
    return Path('/proc/sys/kernel/random/boot_id').read_text(encoding='ascii').strip()
