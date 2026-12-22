"""Calibration and metric conversion for Light ESS on the rectified D455 IR pair."""
from dataclasses import dataclass

import numpy as np


WIDTH, HEIGHT = 480, 288


@dataclass(frozen=True)
class StereoPair:
    crop: tuple  # x, y, width, height in both rectified images
    left: np.ndarray
    right: np.ndarray
    baseline: float


def calibration(width, height, left_p, right_p):
    """Centre crop to the network aspect ratio, then resize about pixel centres."""
    left, right = [np.asarray(p, float).reshape(3, 4) for p in (left_p, right_p)]
    if (width < WIDTH or height < HEIGHT or not np.isfinite([left, right]).all()
            or not np.allclose(left[2], [0, 0, 1, 0]) or not np.allclose(right[2], left[2])
            or min(left[0, 0], left[1, 1]) <= 0 or not np.allclose(left[:, :3], right[:, :3], atol=0.01)
            or not np.allclose([left[0, 1], left[1, 0], left[0, 3], left[1, 3], right[1, 3]], 0, atol=0.01)):
        raise ValueError("Expected a horizontally rectified stereo pair with common intrinsics")
    baseline = -right[0, 3] / right[0, 0]
    if not 0 < baseline < 1:
        raise ValueError("Missing or reversed right-camera projection baseline")
    # Exactly 5:3 even for a source width that is not divisible by five.
    unit = min(width // 5, height // 3)
    w, h = 5 * unit, 3 * unit
    x, y = (width - w) // 2, (height - h) // 2
    scale = WIDTH / w
    affine = np.array([[scale, 0, (0.5 - x) * scale - 0.5],
                       [0, scale, (0.5 - y) * scale - 0.5], [0, 0, 1]])
    return StereoPair((x, y, w, h), affine @ left, affine @ right, baseline)


def prepare_ir(image, crop):
    """NVIDIA accepts RGB8/BGR8. Preserve the rectified Y8 signal in each channel."""
    import cv2
    x, y, w, h = crop
    mono = cv2.resize(image[y:y+h, x:x+w], (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(mono, cv2.COLOR_GRAY2RGB)


def metric_depth(pixels, pair, focal, translation, disparity_min=0, disparity_max=0, roi=None):
    """32FC1 optical metres; low-confidence (-1), zero, and nonfinite samples stay NaN."""
    if (pixels.shape != (HEIGHT, WIDTH) or not np.isclose(focal, pair.left[0, 0], rtol=0.005)
            or not np.isclose(abs(translation), pair.baseline, rtol=0.005)):
        raise ValueError("Disparity does not match rectified pair dimensions, focal length or baseline")
    valid = np.isfinite(pixels) & (pixels > 0)
    if disparity_max > disparity_min:
        valid &= (pixels >= disparity_min) & (pixels <= disparity_max)
    if roi is not None and any(roi):
        x, y, w, h = roi
        if min(x, y) < 0 or min(w, h) <= 0 or x+w > WIDTH or y+h > HEIGHT:
            raise ValueError("Invalid disparity ROI")
        valid[:y] = valid[y+h:] = False
        valid[:, :x] = valid[:, x+w:] = False
    metres = np.full(pixels.shape, np.nan, dtype=np.float32)
    np.divide(focal * pair.baseline, pixels, out=metres, where=valid)
    return metres
