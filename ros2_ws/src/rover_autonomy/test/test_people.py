import math
import struct
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from rover_autonomy import people_tensorrt, person_inference
from rover_autonomy.people import decode_nanodet, image_bgr, image_stamp_ns, letterbox, nanodet_heads
from rover_autonomy.people import pixel_bearing, range_in_sector
from rover_autonomy.person_inference import CPU, CUDA, INPUT_SHAPE, Detector


def model_outputs():
    return [np.zeros((1, size ** 2, channels), np.float32)
            for size in (52, 26, 13, 7) for channels in (80, 32)]


def test_provider_probe_falls_through_to_cuda_and_runtime_failure_switches_to_cpu(monkeypatch, tmp_path):
    calls = []
    threads = []

    def trt(_path):
        calls.append("tensorrt")
        raise RuntimeError("build failed")

    class Options:
        def add_session_config_entry(self, *_args):
            pass

    class Session:
        def __init__(self, _path, sess_options, providers):
            assert sess_options.intra_op_num_threads == sess_options.inter_op_num_threads == 1
            self.providers = providers
            self.runs = 0
            calls.append(providers[0])

        def get_providers(self):
            return self.providers

        def get_inputs(self):
            return [SimpleNamespace(name="images")]

        def disable_fallback(self):
            pass

        def run(self, _outputs, inputs):
            assert inputs["images"].shape == INPUT_SHAPE
            self.runs += 1
            if self.providers[0] == CUDA and self.runs > 1:
                raise RuntimeError("provider failed")
            return model_outputs()

    release = tmp_path / "nv_tegra_release"
    release.touch()
    monkeypatch.setattr(person_inference, "JETSON_RELEASE", release)
    monkeypatch.setattr(person_inference, "sys", SimpleNamespace(platform="linux"))
    monkeypatch.setattr(people_tensorrt, "open_engine", trt)
    monkeypatch.setitem(sys.modules, "cv2", SimpleNamespace(setNumThreads=threads.append))
    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace(
        SessionOptions=Options, InferenceSession=Session, get_available_providers=lambda: [CPU, CUDA]))
    detector = Detector("model.onnx", nanodet_heads)
    assert detector.rate_hz == 5 and detector.backend.endswith(CUDA)
    assert len(detector(np.zeros(INPUT_SHAPE, np.float32))) == 8
    assert detector.rate_hz == 1 and detector.backend.endswith(CPU)
    assert calls == ["tensorrt", CUDA, CPU]
    assert threads == [1]


def test_engine_build_reuses_only_the_matching_model_and_runtime(monkeypatch, tmp_path):
    calls = []

    def build(args, **_kwargs):
        from pathlib import Path

        candidate = Path(next(arg.split("=", 1)[1] for arg in args if arg.startswith("--saveEngine=")))
        candidate.write_bytes(b"plan")
        calls.append(args)
        return SimpleNamespace(returncode=0, stdout="")

    monkeypatch.setitem(sys.modules, "fcntl", SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *_: None))
    monkeypatch.setattr(people_tensorrt.shutil, "which", lambda _: "trtexec")
    monkeypatch.setattr(people_tensorrt.subprocess, "run", build)
    model = tmp_path / "model.onnx"
    cache = tmp_path / "cache"

    def load(plan):
        return plan.read_bytes()

    model.write_bytes(b"first")
    assert people_tensorrt.load_or_build(model, "10.3", cache, load) == b"plan"
    assert people_tensorrt.load_or_build(model, "10.3", cache, load) == b"plan"
    assert len(calls) == 1
    assert "--fp16" in calls[0] and "--skipInference" in calls[0]
    assert people_tensorrt.load_or_build(model, "10.4", cache, load) == b"plan"
    model.write_bytes(b"second")
    assert people_tensorrt.load_or_build(model, "10.3", cache, load) == b"plan"
    assert len(calls) == 3
    assert len(list(cache.glob("*.engine"))) == 3


def test_image_conversion_preserves_row_padding_and_raw_mount_rotation():
    data = bytes([1, 2, 3, 4, 5, 6, 99, 7, 8, 9, 10, 11, 12, 99])
    img = image_bgr(data, 2, 2, 7, "rgb8", True)
    np.testing.assert_array_equal(img, [[[12, 11, 10], [9, 8, 7]], [[6, 5, 4], [3, 2, 1]]])
    assert image_bgr(data, 2, 2, 6, "rgb8", False) is None


@pytest.mark.parametrize("flag,order", [(0, ">"), (1, "<")])
def test_raw_image_stamp_ignores_pixel_payload(flag, order):
    encapsulation = bytes((0, flag, 0, 0))
    packet = encapsulation + struct.pack(order + "iI", 987, 654_321)
    assert image_stamp_ns(packet + b"pixels") == 987_000_654_321
    assert image_stamp_ns(packet[:-1]) is None
    assert image_stamp_ns(encapsulation + struct.pack(order + "iI", 1, 1_000_000_000)) is None


def test_raw_image_stamp_matches_ros_serialization():
    pytest.importorskip("rclpy")
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image

    image = Image()
    image.header.stamp.sec = 123
    image.header.stamp.nanosec = 456
    assert image_stamp_ns(serialize_message(image)) == 123_000_000_456

# optical (x right, y down, z forward) -> base_link (x forward, y left, z up)
R_UPRIGHT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def test_decode_keeps_people_and_suppresses_duplicates():
    outputs = model_outputs()
    classes, distances = outputs[:2]
    i = 20 * 52 + 10
    classes[0, i:i + 4, 0] = [0.9, 0.8, 0.7, 0.2]
    classes[0, i + 2, 1] = 0.95
    distances[0, i:i + 4, 5::8] = 40
    boxes = decode_nanodet(reversed(outputs), (480, 640), (.65, .65), (0, 52))
    np.testing.assert_allclose(boxes, [[43.5 / .65, 71.5 / .65, 123.5 / .65, 151.5 / .65, .9]])
    assert len(nanodet_heads(outputs[:6])) == 3
    assert decode_nanodet(model_outputs(), (480, 640), (.65, .65), (0, 52)).shape == (0, 5)


def test_letterbox_produces_contiguous_normalized_rgb():
    image = np.full((480, 640, 3), [10, 20, 30], np.uint8)
    blob, scale, pad = letterbox(image)
    assert blob.shape == INPUT_SHAPE and blob.dtype == np.float32 and blob.flags.c_contiguous
    assert scale == (.65, .65) and pad == (0, 52)
    mean, std = [103.53, 116.28, 123.675], [57.375, 57.12, 58.395]
    np.testing.assert_allclose(blob[0, :, 52, 0], (np.array([30, 20, 10]) - mean) / std, rtol=1e-6)
    np.testing.assert_allclose(blob[0, :, 51, 0], -np.array(mean) / std, rtol=1e-6)


def test_letterbox_is_equivalent_on_a_nonuniform_image():
    import cv2
    from rover_autonomy.people import RGB_MEAN, RGB_STD

    image = np.random.default_rng(40).integers(0, 256, (360, 640, 3), dtype=np.uint8)
    out = np.zeros((416, 416, 3), np.uint8)
    out[91:325] = cv2.resize(image, (416, 234), interpolation=cv2.INTER_AREA)[:, :, ::-1]
    expected = ((out.astype(np.float32) - RGB_MEAN) / RGB_STD).transpose(2, 0, 1)[None]
    np.testing.assert_array_equal(letterbox(image)[0], expected)


def test_bearing_left_of_centre_is_positive():
    assert abs(pixel_bearing(320, 240, 400, 400, 320, 240, R_UPRIGHT)) < 1e-9
    b = pixel_bearing(120, 240, 400, 400, 320, 240, R_UPRIGHT)
    assert abs(b - math.atan(200 / 400)) < 1e-9


def test_range_takes_the_legs_not_the_wall_behind():
    legs = np.array([[2.0, 0.05], [2.0, -0.05]] * 10)
    wall = np.c_[np.full(40, 5.0), np.linspace(-0.4, 0.4, 40)]
    r = range_in_sector(np.vstack([legs, wall]), 0.0, math.radians(5))
    assert abs(r - 2.0) < 0.05
    assert range_in_sector(wall, math.pi / 2, math.radians(5)) is None
