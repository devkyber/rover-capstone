"""Producer regressions: source time survives alignment, transport and rewind."""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace as Msg

import pytest


def station_handler():
    # Execute the shipped socket callback with transport substituted, without ROS.
    path = Path(__file__).parents[1] / 'rover_drive/station_link.py'
    cls = next(n for n in ast.parse(path.read_text(encoding='utf8')).body
               if isinstance(n, ast.ClassDef) and n.name == 'StationLink')
    method = next(n for n in cls.body if getattr(n, 'name', '') == '_on_message')
    namespace = dict(json=json, math=math, clock_epoch=lambda: 'boot',
                     time=Msg(monotonic_ns=lambda: 10_000_000_000),
                     FaceCorrection=lambda: Msg(header=Msg()))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), namespace)
    return namespace['_on_message']


@pytest.mark.parametrize('delay', (0, 2.07, 5.0))
@pytest.mark.parametrize('wall', (20, -20))
def test_click_keeps_source_stamp(delay, wall):
    received = []
    node = Msg(pub_inv=Msg(publish=received.append), event=lambda *_: None,
               get_clock=lambda: Msg(now=lambda: Msg(to_msg=lambda: wall)))
    click = 10_000_000_000 - round(delay * 1e9)
    station_handler()(node, None, dict(type='flip', inverted=True,
                      face_clock_epoch='boot', face_stamp_ns=str(click)))
    assert len(received) == 1
    assert received[0].face_stamp_ns == click
    assert received[0].face_clock_epoch == 'boot' and received[0].face_confirmed


@pytest.mark.parametrize('fields', ({}, {'face_stamp_ns': '123'},
    {'face_stamp_ns': '123', 'face_clock_epoch': 'old'},
    {'face_stamp_ns': 'invalid', 'face_clock_epoch': 'boot'}))
def test_missing_or_old_epoch_is_not_restamped(fields):
    node = Msg(pub_inv=Msg(publish=lambda _: pytest.fail('invented face evidence')))
    station_handler()(node, None, dict(type='flip', inverted=True, **fields))


def test_ping_exports_steady_clock_epoch():
    packets = []
    station_handler()(Msg(), Msg(send=packets.append), dict(type='ping', id=4))
    packet = json.loads(packets[0])
    assert packet == dict(type='pong', id=4, face_stamp_ns='10000000000', face_clock_epoch='boot')
