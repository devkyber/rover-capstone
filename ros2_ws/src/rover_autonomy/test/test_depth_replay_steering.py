"""Capture-time steering selection for the native boot replay."""
import copy
from pathlib import Path
import subprocess
import sys

import pytest

from replay_depth_vacancy import frame_laser, select_steering, select_held_steering, yaw_events

NAMES = ['FL','FR','RL','RR']


def test_native_yaw_bracket_includes_only_received_samples_and_preserves_invalid_rate():
    samples = [(101, 0.1, -.2), (110, 0.11, .3), (120, 0.12, None)]
    events = []
    index = yaw_events(samples, 0, 110, events)
    assert index == 2 and events == ['yaw 0.1 -0.2', 'yaw 0.11 0.3']
    assert yaw_events(samples, index, 110, events) == index
    assert yaw_events(samples, index, 120, events) == 3
    assert len(events) == 3 and events[-1] == 'yaw 0.12 nan'


def test_native_laser_mount_follows_chassis_face_without_fabricating_missing_tf():
    import numpy as np
    face = np.diag([1., -1., -1., 1.])
    mount = np.eye(4)
    mount[:3, 3] = [.1, .02, .07]
    assert frame_laser({}, face) == []
    pose = frame_laser({('chassis_link', 'laser'): mount}, face)
    assert pose == [1., 0., 0., 0., -1., 0., 0., 0., -1., .1, -.02, -.07]


def test_steering_import_needs_no_optional_replay_dependencies():
    # Humble's launch_testing imports each file from a directory collection
    # hook, where an importorskip can skip the entire directory on pytest 6.
    code = "\n".join([
        "import sys",
        "sys.path.insert(0, sys.argv[1])",
        "from replay_depth_vacancy import select_steering",
        "assert select_steering([], [], 1, 1, 1.)['state'] == 'missing'",
        "assert not {'mcap', 'mcap_ros2', 'scipy', 'numpy', 'yaml'} & sys.modules.keys()",
    ])
    subprocess.run([sys.executable, "-I", "-S", "-c", code,
                    str(Path(__file__).resolve().parent)], check=True)


def status(stamp, angle=0.):
    return dict(ready=True,bus_failures=0,wheel_write=dict(stamp_ns=stamp),
                steer_deg={n:angle for n in NAMES})


def test_steering_is_selected_at_capture_and_receipt_without_future_or_stale_feedback():
    rows=[(100,status(90)),(200,status(190,90.))]
    # The second report arrived after this exposure was received.
    selected=select_steering(rows,NAMES,185,199,100e-9)
    assert selected['state']=='straight' and selected['stamp_ns']==90
    assert selected['received_ns']==100 and selected['age_s']==95e-9
    # Use the exact age boundary, then fail closed one nanosecond beyond it.
    assert select_steering(rows,NAMES,190,199,100e-9)['state']=='straight'
    assert select_steering(rows,NAMES,191,199,100e-9)['reason']=='stale'
    # A report received later may contain a wheel write newer than the image.
    assert select_steering(rows,NAMES,180,200,100e-9)['stamp_ns']==90
    assert select_steering(rows[1:],NAMES,180,200,100e-9)['reason']=='future_only'
    assert select_steering(rows,NAMES,200,200,100e-9)['state']=='outward'


@pytest.mark.parametrize('change',[
    {'ready':False}, {'bus_failures':1}, {'steer_deg':{}},
    {'steer_deg':{n:float('nan') for n in NAMES}}, {'wheel_write':None},
])
def test_startup_fault_and_invalid_feedback_cannot_reuse_older_healthy_angles(change):
    bad=copy.deepcopy(status(190)); bad.update(change)
    result=select_steering([(100,status(90)),(200,bad)],NAMES,200,200,1.)
    assert result['state']=='missing'
    assert result['angles_deg'] is None


def test_never_uses_a_command_instead_of_missing_measured_steering():
    commanded=status(90)
    commanded['commanded_steer_deg']=commanded.pop('steer_deg')
    assert select_steering([(100,commanded)],NAMES,100,100,1.)['state']=='missing'


def test_held_lag_uses_capture_and_receipt_causal_wheel_feedback_and_expires():
    states=[(100,status(90)),(200,status(190))]
    wheels=[(110,100,[0.]*4,[20.]*4,True),(300,150,[90.]*4,[0.]*4,True)]
    got=select_held_steering(states,wheels,NAMES,180,200,50e-9,20e-9)
    assert got['stamp_ns']==100 and got['angles_deg']==[0.]*4
    assert got['reason']=='held_lag' and got['rates_deg_s']==[20.]*4
    # A later receipt cannot leak into an earlier preview.
    assert select_held_steering(states,wheels,NAMES,180,300,50e-9,20e-9)['stamp_ns']==150
    assert select_held_steering(states,wheels,NAMES,400,400,50e-9,20e-9)['state']=='missing'
    fault=copy.deepcopy(states); fault[-1][1]['bus_failures']=1
    assert select_held_steering(fault,wheels,NAMES,180,300,1.,.24)['state']=='missing'
