"""Export the pinned OpenCV Zoo NanoDet ONNX into the ROS package offline."""

import argparse
from hashlib import sha256
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile

UPSTREAM_SHA256 = "4b82da9944b88577175ee23a459dce2e26e6e4be573def65b1055dc2d9720186"
PACKAGE = Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_autonomy"


def deployment_graph(source, input_shape):
    import onnx

    model = onnx.load_model_from_string(source)
    weights = {weight.name for weight in model.graph.initializer}
    image, = [arg for arg in model.graph.input if arg.name not in weights]
    tensor = image.type.tensor_type
    dims = tensor.shape.dim
    if tensor.elem_type != onnx.TensorProto.FLOAT or len(dims) != len(input_shape):
        raise ValueError("expected one float32 NCHW image input")
    for dim, size in zip(dims, input_shape):
        if dim.HasField("dim_value") and dim.dim_value != size:
            raise ValueError(f"source image shape disagrees with required shape {input_shape}")
        dim.dim_value = size
    model = onnx.shape_inference.infer_shapes(model)
    onnx.checker.check_model(model)
    return model.SerializeToString(deterministic=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="local 3,800,954-byte OpenCV Zoo ONNX")
    args = parser.parse_args()
    source = args.source.read_bytes()
    if sha256(source).hexdigest() != UPSTREAM_SHA256:
        parser.error("the input must be the pinned full ONNX from OpenCV Zoo (see models/NOTICE)")
    sys.path.insert(0, str(PACKAGE))
    from rover_autonomy.person_inference import INPUT_SHAPE, MODEL_NAME

    graph = deployment_graph(source, INPUT_SHAPE)
    dest = PACKAGE / "models" / MODEL_NAME
    tmp = None
    try:
        with NamedTemporaryFile(dir=dest.parent, delete=False) as output:
            tmp = Path(output.name)
            output.write(graph)
        tmp.chmod(0o644)
        tmp.replace(dest)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)
    print(dest)


if __name__ == "__main__":
    main()
