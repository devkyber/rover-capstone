"""Astra 22 producer-to-wheel regressions, with both axes and command sources."""
import itertools
import math
from pathlib import Path
import sys
from types import SimpleNamespace as Msg

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'rover_drive/test'))
import check_drive_equivalence as f
import check_face_replay as replay
from test_face_provenance import station_handler
from rover_estimation.estimator import Estimator, EstimatorConfig, GRAVITY


def alignment(axis, face, rewind=False):
    e = Estimator(EstimatorConfig(), [], .1, axis=axis)
    angle = math.radians(135 if face else 45)
    up = (math.sin(angle), 0., math.cos(angle)) if axis == 'pitch' else (
        0., math.sin(angle), math.cos(angle))
    result = []
    for i in range(801):
        source = 1 + i / 200
        ros = source - (5 if rewind and i >= 400 else 0)
        e.add_imu(ros, (0., 0., 0.), np.array(up) * GRAVITY, face_time=source)
        st = e.flip_status
        assert st.state == 'TRANSITION'
        if i % 10 == 0:
            stamp = round(st.confirmed_at * 1e9) if st.confirmed_at is not None else None
            result.append((source, 'face', st.inverted, 3, stamp))
    assert e.aligned and e.inverted == face and st.confirmed_at is not None
    return result


def correction(click, delivery, face):
    received = []
    node = Msg(pub_inv=Msg(publish=received.append), event=lambda *_: None,
               get_clock=lambda: Msg(now=lambda: Msg(to_msg=lambda: delivery)))
    station_handler()(node, None, dict(type='flip', inverted=face,
        face_stamp_ns=str(round(click * 1e9)), face_clock_epoch='boot'))
    assert len(received) == 1 and received[0].face_stamp_ns == round(click * 1e9)
    return delivery, 'correction', face, received[0].face_stamp_ns


def scenarios(axis):
    for face in (False, True):
        for rewind in (False, True):
            incoming = alignment(axis, face, rewind)
            begin = 4.3 if rewind else 2.3
            for mode in ('cold', 'latched', 'warm'):
                reports = incoming if mode == 'warm' else [r for r in incoming if r[0] >= begin]
                if mode == 'latched':
                    reports = [correction(.3, begin - .01, not face)] + reports
                if mode == 'warm':
                    reports = [(.3, 'face', not face, int(not face), 300_000_000)] + reports
                yield f'alignment-{face}-{rewind}-{mode}', face, reports, begin + .01
    for delay in (0, 2.07, 5.0):
        reports = [(.3, 'face', True, 1, 300_000_000)] + replay.reports(axis, 'between')
        reports.append(correction(.45, .45 + delay, False))
        yield f'delayed-click-{delay}', True, reports, max(2.53, .46 + delay)


def main(executable):
    f.REFERENCE = f.load_reference()
    params = yaml.safe_load((f.PACKAGE / 'config/rover.yaml').read_text(encoding='utf8'))['drive']['ros__parameters']
    count = 0
    for axis, source, sim in itertools.product(('roll', 'pitch'), ('nav', 'teleop'), (False, True)):
        config = dict(params, flip_axis=axis, port='sim')
        for name, face, incoming, begin in scenarios(axis):
            warmup = [(j / 50, 'cycle') for j in range(round(begin * 50))]
            commands = [e for j in range(50) for e in (
                f.command(round(begin + .02 * j, 7), vy=.02, source=source),
                (round(begin + .02 * j, 7), 'cycle'))]
            events = sorted(warmup + incoming + commands, key=lambda e: e[0])
            oracle = sorted(warmup + [(0., 'correction', face, 0)] + commands, key=lambda e: e[0])
            expected = f.reference_trace(config, oracle, sim)[-50:]
            rows = f.compare(executable, name, config, events, sim)[-50:]
            for row, truth in zip(rows, expected):
                assert row[0]['inverted'] == face and row[0]['wheel_write']['moving'], name
                assert f.equal(row[1:], truth[1:]), name
            count += 1
    assert count == 120
    print(f'Astra 22: {count} producer histories, {count * 50} moving cycles; zero wrong writes or stops')


if __name__ == '__main__':
    main(sys.argv[1])
