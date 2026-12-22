"""Build and run the static NanoDet plan with JetPack's TensorRT and CUDA."""

import ctypes as c
from hashlib import sha256
import os
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

import numpy as np

from .person_inference import INPUT_SHAPE


def load_or_build(model, version, cache, load):
    import fcntl

    cache.mkdir(parents=True, exist_ok=True)
    digest = sha256(model.read_bytes()).hexdigest()
    plan = cache / f"nanodet-{digest}-trt-{version}-fp16.engine"
    with plan.with_suffix(".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if plan.is_file():
            try:
                return load(plan)
            except RuntimeError:
                # TensorRT plans are device-specific. Regenerate an incompatible cache entry.
                pass
        trtexec = shutil.which("trtexec")
        if trtexec is None:
            target = Path("/usr/src/tensorrt/bin/trtexec")
            if not os.access(target, os.X_OK):
                raise RuntimeError("trtexec is missing (JetPack package libnvinfer-bin)")
            trtexec = str(target)
        with TemporaryDirectory(dir=cache) as tmp:
            candidate = Path(tmp) / "nanodet.engine"
            built = subprocess.run(
                [trtexec, f"--onnx={model}", f"--saveEngine={candidate}", "--fp16",
                 "--memPoolSize=workspace:256", "--skipInference"],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                timeout=180, check=False,
            )
            if built.returncode or not candidate.is_file():
                raise RuntimeError(f"trtexec failed: {built.stdout[-2000:].strip()}")
            inference = load(candidate)
            try:
                candidate.replace(plan)
            except OSError:
                inference.close()
                raise
            return inference


class Cuda:
    """Small CUDA Runtime adapter using JetPack's lib instead of a pip wheel."""

    def __init__(self):
        try:
            lib = c.CDLL("libcudart.so.12")
        except OSError:
            lib = c.CDLL("/usr/local/cuda/lib64/libcudart.so.12")
        self.lib = lib
        lib.cudaGetDeviceCount.argtypes = [c.POINTER(c.c_int)]
        lib.cudaMalloc.argtypes = [c.POINTER(c.c_void_p), c.c_size_t]
        lib.cudaFree.argtypes = [c.c_void_p]
        lib.cudaStreamCreate.argtypes = [c.POINTER(c.c_void_p)]
        lib.cudaStreamDestroy.argtypes = [c.c_void_p]
        lib.cudaStreamSynchronize.argtypes = [c.c_void_p]
        lib.cudaMemcpy.argtypes = [c.c_void_p, c.c_void_p, c.c_size_t, c.c_int]
        count = c.c_int()
        self.call("cudaGetDeviceCount", c.byref(count))
        if not count.value:
            raise RuntimeError("CUDA could not find a device")

    def call(self, name, *args):
        code = getattr(self.lib, name)(*args)
        if code:
            raise RuntimeError(f"{name} returned CUDA error {code}")


class Engine:
    def __init__(self, plan, trt, cuda, runtime):
        self.cuda, self.runtime = cuda, runtime
        self.stream = c.c_void_p()
        self.buffers = {}
        self.outputs = {}
        self.engine = runtime.deserialize_cuda_engine(plan.read_bytes())
        if self.engine is None:
            raise RuntimeError(f"TensorRT could not deserialize {plan}")
        self.context = self.engine.create_execution_context()
        if self.context is None:
            raise RuntimeError("TensorRT could not create an execution context")
        input_names = []
        try:
            cuda.call("cudaStreamCreate", c.byref(self.stream))
            for i in range(self.engine.num_io_tensors):
                name = self.engine.get_tensor_name(i)
                shape = tuple(self.engine.get_tensor_shape(name))
                if (not shape or min(shape) <= 0 or
                        self.engine.get_tensor_dtype(name) != trt.float32 or
                        self.engine.get_tensor_format(name) != trt.TensorFormat.LINEAR):
                    raise RuntimeError(f"Expected static linear float32 tensor {name}")
                if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                    if shape != INPUT_SHAPE:
                        raise RuntimeError(f"Unexpected TensorRT image shape {shape}")
                    input_names.append(name)
                else:
                    self.outputs[name] = np.empty(shape, np.float32)
                address = c.c_void_p()
                cuda.call("cudaMalloc", c.byref(address), int(np.prod(shape)) * 4)
                self.buffers[name] = address
                if not self.context.set_tensor_address(name, address.value):
                    raise RuntimeError(f"Could not bind TensorRT tensor {name}")
            if len(input_names) != 1:
                raise RuntimeError("Expected one TensorRT image input")
            self.input = self.buffers[input_names[0]]
        except Exception:
            self.close()
            raise

    def __call__(self, blob):
        self.cuda.call("cudaMemcpy", self.input, blob.ctypes.data, blob.nbytes, 1)  # host to device
        if not self.context.execute_async_v3(self.stream.value):
            raise RuntimeError("TensorRT inference failed")
        self.cuda.call("cudaStreamSynchronize", self.stream)
        for name, output in self.outputs.items():
            self.cuda.call("cudaMemcpy", output.ctypes.data, self.buffers[name], output.nbytes, 2)
        return tuple(self.outputs.values())

    def close(self):
        self.context = None
        for address in self.buffers.values():
            self.cuda.lib.cudaFree(address)
        self.buffers.clear()
        if self.stream:
            self.cuda.lib.cudaStreamDestroy(self.stream)
            self.stream = c.c_void_p()


def open_engine(model):
    import tensorrt as trt

    cuda = Cuda()
    logger = trt.Logger(trt.Logger.WARNING)
    runtime = trt.Runtime(logger)
    cache = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "rover-capstone/people"
    return load_or_build(model, trt.__version__, cache,
                         lambda plan: Engine(plan, trt, cuda, runtime))
