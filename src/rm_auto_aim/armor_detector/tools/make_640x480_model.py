#!/usr/bin/env python3
"""Make the fixed 4:3 model used by the OpenVINO GPU backend.

The exported model stores 80x80/40x40/20x20 reshape and grid tensors as
constants. OpenVINO cannot reshape those constants automatically, so this
script rewrites them for a 640x480 network while leaving all weights unchanged.
"""

from pathlib import Path

import numpy as np
import onnx
from onnx import numpy_helper


HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parent / "model"
SOURCE = MODEL_DIR / "0526.onnx"
OUTPUT = MODEL_DIR / "0526_640x480.onnx"

INPUT_WIDTH = 640
INPUT_HEIGHT = 480


def main():
    model = onnx.load(SOURCE)

    reshape_names = {
        "/m/model.24/Constant_output_0": (80, 80, 60, 80),
        "/m/model.24/Constant_4_output_0": (40, 40, 30, 40),
        "/m/model.24/Constant_8_output_0": (20, 20, 15, 20),
    }
    grid_names = {
        "/m/model.24/Constant_2_output_0": (60, 80),
        "/m/model.24/Constant_6_output_0": (30, 40),
        "/m/model.24/Constant_10_output_0": (15, 20),
    }

    seen = set()
    for initializer in model.graph.initializer:
        if initializer.name in reshape_names:
            old_h, old_w, new_h, new_w = reshape_names[initializer.name]
            value = numpy_helper.to_array(initializer)
            expected = [1, 3, 22, old_h, old_w]
            if value.tolist() != expected:
                raise RuntimeError(f"unexpected reshape {initializer.name}: {value.tolist()}")
            replacement = np.asarray([1, 3, 22, new_h, new_w], dtype=value.dtype)
            initializer.CopyFrom(numpy_helper.from_array(replacement, initializer.name))
            seen.add(initializer.name)
        elif initializer.name in grid_names:
            new_h, new_w = grid_names[initializer.name]
            value = numpy_helper.to_array(initializer)
            replacement = value[:, :, :new_h, :new_w, :].copy()
            initializer.CopyFrom(numpy_helper.from_array(replacement, initializer.name))
            seen.add(initializer.name)

    missing = (set(reshape_names) | set(grid_names)) - seen
    if missing:
        raise RuntimeError(f"model constants not found: {sorted(missing)}")

    input_shape = model.graph.input[0].type.tensor_type.shape
    input_shape.dim[2].dim_value = INPUT_HEIGHT
    input_shape.dim[3].dim_value = INPUT_WIDTH

    onnx.checker.check_model(model, full_check=False)
    onnx.save(model, OUTPUT)
    print(f"saved {OUTPUT}")


if __name__ == "__main__":
    main()
