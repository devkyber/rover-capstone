"""Select one inference backend for the packaged NanoDet ONNX graph."""

from pathlib import Path
import sys

import numpy as np

MODEL_NAME = "object_detection_nanodet_2022nov.onnx"
INPUT_SIZE = 416
INPUT_SHAPE = (1, 3, INPUT_SIZE, INPUT_SIZE)
CPU_RATE_HZ = 1.0
GPU_RATE_HZ = 5.0
CUDA = "CUDAExecutionProvider"
CPU = "CPUExecutionProvider"
JETSON_RELEASE = Path("/etc/nv_tegra_release")


def _ort_backend(ort, model, provider):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    options.add_session_config_entry("session.intra_op.allow_spinning", "0")
    session = ort.InferenceSession(str(model), sess_options=options, providers=[provider])
    session.disable_fallback()
    if session.get_providers()[0] != provider:
        raise RuntimeError(f"initialized as {session.get_providers()[0]}")
    name = session.get_inputs()[0].name
    return lambda blob: session.run(None, {name: blob})


def _opencv_backend(cv2, model):
    net = cv2.dnn.readNetFromONNX(str(model))
    net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
    net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
    names = net.getUnconnectedOutLayersNames()

    def run(blob):
        net.setInput(blob)
        return net.forward(names)

    return run


class Detector:
    """Probe under load at startup and fall through on an inference failure."""

    def __init__(self, path, validate):
        import cv2

        cv2.setNumThreads(1)
        self.failures = []
        self.validate = validate
        self.backends = iter(self._backends(Path(path), cv2))
        self.run = None
        self._select_backend()

    @staticmethod
    def _backends(path, cv2):
        if sys.platform == "linux" and JETSON_RELEASE.is_file():
            from .people_tensorrt import open_engine
            yield "tensorrt", True, lambda: open_engine(path)
        try:
            import onnxruntime as ort
        except (ImportError, OSError):
            pass
        else:
            available = ort.get_available_providers()
            for provider in (CUDA, CPU):
                if provider in available:
                    yield f"onnxruntime:{provider}", provider == CUDA, (
                        lambda provider=provider: _ort_backend(ort, path, provider))
        yield "opencv:cpu", False, lambda: _opencv_backend(cv2, path)

    @property
    def rate_hz(self):
        return GPU_RATE_HZ if self.gpu else CPU_RATE_HZ

    def _select_backend(self):
        probe = np.zeros(INPUT_SHAPE, np.float32)
        for name, gpu, create in self.backends:
            run = None
            try:
                run = create()
                self.validate(run(probe))
            except Exception as exc:
                self.failures.append(f"{name}: {exc}")
                if hasattr(run, "close"):
                    run.close()
                continue
            self.run, self.backend, self.gpu = run, name, gpu
            return
        raise RuntimeError("; ".join(self.failures))

    def __call__(self, blob):
        while True:
            try:
                return self.run(blob)
            except Exception as exc:
                self.failures.append(f"{self.backend}: {exc}")
                self.close()
                self._select_backend()

    def close(self):
        if hasattr(self.run, "close"):
            self.run.close()
        self.run = None
