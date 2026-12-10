"""Batched pose2d inference on in-memory frames: grayscale crops in,
sub-pixel keypoints out. Load the model with `model.load_pose_model`.
"""

import numpy as np
import torch
import torch.nn.functional as F

from spotlight.postprocessing.pose2d.constants import INPUT_SIZE
from spotlight.postprocessing.pose2d.decode import (
    DEFAULT_DECODE_WINDOW,
    decode_heatmaps,
)
from spotlight.postprocessing.pose2d.model import RepVGGPoseModel


@torch.no_grad()
def predict_poses(
    model: RepVGGPoseModel,
    frames: np.ndarray,
    batch_size: int = 128,
    decode_window: int = DEFAULT_DECODE_WINDOW,
) -> tuple[np.ndarray, np.ndarray]:
    """Runs `model` on square grayscale frames, resizing them to its input
    size and decoding its heatmaps (see `decode.decode_heatmaps`) on the
    model's own device, in the model's own dtype.

    Args:
        model: Pose model, e.g. from `model.load_pose_model`.
        frames: `(n, size, size)` uint8 grayscale frames (aligned crops, at
            any resolution).
        batch_size: Frames per forward pass.
        decode_window: See `decode.decode_heatmaps` (1 is a plain argmax).

    Returns:
        `(poses, keypoint_scores)`: `(n, n_keypoints, 2)` x/y in `frames`'
        own pixels, and `(n, n_keypoints)` peak scores, both float32.
    """
    param = next(model.parameters())
    frame_size = frames.shape[-1]
    all_poses, all_scores = [], []
    for start in range(0, len(frames), batch_size):
        batch = torch.from_numpy(frames[start : start + batch_size]).to(param.device)
        batch = batch[:, None].float() / 255.0
        # Bilinear without antialiasing matches `cv2.resize`'s default
        # (exactly so at the usual 2x downsampling, 900 to 450).
        batch = F.interpolate(
            batch, size=(INPUT_SIZE, INPUT_SIZE), mode="bilinear", align_corners=False
        )
        heatmaps = model(batch.expand(-1, 3, -1, -1).to(param.dtype))
        points, scores = decode_heatmaps(heatmaps, decode_window)
        all_poses.append((points * (frame_size / heatmaps.shape[-1])).cpu().numpy())
        all_scores.append(scores.cpu().numpy())
    return np.concatenate(all_poses), np.concatenate(all_scores)
