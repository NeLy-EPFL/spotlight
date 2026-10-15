#!/usr/bin/env python
"""Runs a trained pose2d checkpoint over every frame of one aligned-domain
video, producing a dense pose `.h5` (see
`spotlight.postprocessing.pose2d.io_utils`) with `is_label` all
False, so it can be ported into a `.slp` for GUI correction via
`slp_convert_h5.py --h5-to-slp`.

Spotlight's aligned videos are padded with black on the bottom and right up to
a multiple of 16 (e.g. 912x912 for a 900x900 crop), so frames are cropped to
their top-left `crop_size` square before resizing to the model input, and
output coordinates are in that crop's pixels.

Usage:
    python scripts/postprocessing/model_training/pose2d/infer.py \\
        --checkpoint-path bulk_data/.../best.fp32.pt \\
        --video-path .../postprocessed/aligned_behavior_video.mp4 \\
        --skeleton-json-path <JSON file from extract_metadata_from_initial_slp.py> \\
        --output-path predictions.h5
"""

import sys
from pathlib import Path

import cv2
import numpy as np
import sleap_io as sio
import torch
import tyro
from loguru import logger
from tqdm import tqdm

from spotlight.postprocessing.pose2d.constants import (
    ALIGNED_FRAME_SIZE,
    INPUT_SIZE,
)
from spotlight.postprocessing.pose2d.decode import (
    DEFAULT_DECODE_WINDOW,
    decode_heatmaps,
)
from spotlight.postprocessing.pose2d.io_utils import (
    check_output_path,
    load_skeleton_json,
    save_pose_h5,
)
from spotlight.postprocessing.pose2d.model import load_pose_model


def main(
    checkpoint_path: Path,
    video_path: Path,
    skeleton_json_path: Path,
    output_path: Path,
    crop_size: int = ALIGNED_FRAME_SIZE,
    batch_size: int = 32,
    decode_window: int = DEFAULT_DECODE_WINDOW,
    override: bool = False,
) -> None:
    """Run inference on every frame of `video_path`.

    Args:
        checkpoint_path: Trained `RepVGGPoseModel` state dict (`train.py`'s
            `best.fp32.pt`/`last.fp32.pt`).
        video_path: Aligned-domain video to run inference on.
        skeleton_json_path: JSON file with the target skeleton, from
            `extract_metadata_from_initial_slp.py` (only its node
            names/order are used).
        output_path: Where to save the dense pose `.h5`. Aborts if this
            already exists, unless `override` is set.
        crop_size: Side length of the aligned crop inside each (padded)
            video frame; see the module docstring.
        batch_size: Frames per inference batch.
        decode_window: Neighborhood for sub-pixel decoding (see
            `decode.decode_heatmaps`); 1 is a plain argmax.
        override: If True, overwrite `output_path` if it already exists.
    """
    check_output_path(output_path, override)
    logger.info(f"Checkpoint: {checkpoint_path}")
    logger.info(f"Video: {video_path}")
    logger.info(f"Skeleton JSON: {skeleton_json_path}")
    logger.info(f"Output: {output_path}")

    device = "cuda" if torch.cuda.is_available() else "cpu"
    model = load_pose_model(checkpoint_path, device)
    n_keypoints = model.head.head.out_channels

    node_names = [n.name for n in load_skeleton_json(skeleton_json_path).nodes]
    if len(node_names) != n_keypoints:
        raise SystemExit(
            f"{skeleton_json_path} has {len(node_names)} nodes, but the "
            f"checkpoint predicts {n_keypoints} keypoints"
        )

    video = sio.Video(filename=str(video_path))
    n_frames, height, width, _channels = video.shape
    if min(height, width) < crop_size:
        raise SystemExit(f"{width}x{height} frames are smaller than {crop_size=}")
    logger.info(f"{n_frames} {width}x{height} frames, device={device}")

    poses = np.full((n_frames, n_keypoints, 2), np.nan, dtype=np.float32)
    keypoint_scores = np.full((n_frames, n_keypoints), np.nan, dtype=np.float32)
    instance_score = np.full(n_frames, np.nan, dtype=np.float32)

    starts = range(0, n_frames, batch_size)
    n_batches = len(starts)
    log_every = max(1, int(0.01 * n_batches))
    is_tty = sys.stdout.isatty()
    iterator = tqdm(starts, mininterval=1.0) if is_tty else starts

    with torch.no_grad():
        for batch_idx, start in enumerate(iterator):
            end = min(start + batch_size, n_frames)
            batch = np.stack([video[i] for i in range(start, end)])
            if batch.shape[-1] == 1:
                batch = np.repeat(batch, 3, axis=-1)
            batch = np.stack(
                [
                    cv2.resize(f[:crop_size, :crop_size], (INPUT_SIZE, INPUT_SIZE))
                    for f in batch
                ]
            )
            tensor = (
                torch.from_numpy(batch).permute(0, 3, 1, 2).float().to(device) / 255.0
            )

            heatmaps = model(tensor)
            heatmap_scale = crop_size / heatmaps.shape[-1]
            points, scores = decode_heatmaps(heatmaps, decode_window)
            scores = scores.cpu().numpy()
            poses[start:end] = points.cpu().numpy() * heatmap_scale
            keypoint_scores[start:end] = scores
            instance_score[start:end] = scores.mean(axis=1)

            if not is_tty and batch_idx % log_every == 0:
                logger.info(f"{start}/{n_frames} frames")

    save_pose_h5(
        output_path, poses, keypoint_scores, instance_score,
        np.zeros(n_frames, dtype=bool), node_names, video_path,
    )  # fmt: skip
    logger.info(f"Saved {n_frames} frames -> {output_path}")


if __name__ == "__main__":
    tyro.cli(main)
