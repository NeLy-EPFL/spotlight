#!/usr/bin/env python
"""Held-out accuracy and jitter of trained checkpoints, e.g. architecture
variants vs their parent, all decoded with the same sub-pixel decoder, in
aligned-frame (900px) pixels.

Accuracy is over a round's validation trials' hand-labeled frames; jitter is
the RMS second difference of the predictions over consecutive frames of a
few trials (from the frame cache), so it is lower for smoother predictions.
This produced the variants table in this directory's README.

Usage:
    python scripts/postprocessing/model_training/pose2d/evaluate_heldout.py \\
        iter2b:450 iter2b_h128:450 iter2b_in384:384
"""

import json
import os
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F
import tyro

from spotlight.postprocessing.pose2d.constants import ALIGNED_FRAME_SIZE, INPUT_SIZE
from spotlight.postprocessing.pose2d.decode import decode_heatmaps
from spotlight.postprocessing.pose2d.io_utils import (
    load_pose_h5,
    parse_trial_identity,
)
from spotlight.postprocessing.pose2d.model import load_pose_model

DATA_ROOT = Path("bulk_data/motion_prior/2dpose_model")
JITTER_TRIALS = ("G213xCI55_260708__fly000_trial000", "Z-2419xMC3__fly001_trial000")


def load_cached_frames(video_path: str, frame_idxs) -> np.ndarray:
    """Grayscale `INPUT_SIZE` frames from `cache_video_frames.py`'s cache."""
    genotype, fly_trial = parse_trial_identity(video_path)
    cache_dir = (
        DATA_ROOT / f"frame_cache/{genotype}__{fly_trial}/{INPUT_SIZE}x{INPUT_SIZE}"
    )
    return np.stack(
        [
            cv2.imread(str(cache_dir / f"frame_{i:09d}.jpg"), cv2.IMREAD_UNCHANGED)
            for i in frame_idxs
        ]
    )


@torch.no_grad()
def predict_heatmaps(
    model: torch.nn.Module, frames: np.ndarray, input_size: int, batch_size: int = 50
) -> torch.Tensor:
    heatmaps = []
    for start in range(0, len(frames), batch_size):
        batch = torch.from_numpy(frames[start : start + batch_size, None]) / 255.0
        batch = F.interpolate(
            batch, size=(input_size, input_size), mode="bilinear", align_corners=False
        )
        heatmaps.append(model(batch.repeat(1, 3, 1, 1)))
    return torch.cat(heatmaps)


def main(
    models: tyro.conf.Positional[list[str]],
    split_round: str = "iter2b",
    checkpoint_name: str = "best.pt",
    jitter_start: int = 5000,
    jitter_n_frames: int = 600,
    decode_windows: tuple[int, ...] = (1, 3, 5),
) -> None:
    """Print held-out error and jitter for each checkpoint and decode window.

    Args:
        models: `<round>:<input_size>` per checkpoint, e.g. `iter2b_h128:450`,
            read from `checkpoints/<round>/<checkpoint_name>`.
        split_round: Round whose `train_val_split.json` and validation
            `*_pose.h5` files (under `labels/rounds/`) define the held-out
            frames.
        checkpoint_name: Checkpoint file in each round's directory
            (`best.pt` for rounds up to iter2c, `best.fp32.pt` after).
        jitter_start: First frame of each jitter trial's stretch.
        jitter_n_frames: Consecutive frames per jitter trial.
        decode_windows: Sub-pixel decoding windows to compare (1 is argmax).
    """
    torch.set_num_threads(int(os.environ.get("OMP_NUM_THREADS", "16")))
    round_dir = DATA_ROOT / "labels/rounds" / split_round
    split = json.loads((round_dir / "train_val_split.json").read_text())
    val_frames, val_points = [], []
    for stem in split["validation"]:
        data = load_pose_h5(round_dir / f"{stem}_pose.h5")
        idxs = np.flatnonzero(data["is_label"])
        val_frames.append(load_cached_frames(data["video_path"], idxs))
        val_points.append(data["poses"][idxs])
    val_frames, val_points = np.concatenate(val_frames), np.concatenate(val_points)
    jitter_frames = [
        load_cached_frames(
            load_pose_h5(
                DATA_ROOT
                / f"labels/final_predictions/{trial}_pose2d_final_predictions.h5"
            )["video_path"],
            range(jitter_start, jitter_start + jitter_n_frames),
        )
        for trial in JITTER_TRIALS
    ]

    for spec in models:
        name, input_size = spec.split(":")
        input_size = int(input_size)
        model = load_pose_model(DATA_ROOT / "checkpoints" / name / checkpoint_name)
        head_channels = model.head.head.in_channels
        val_heatmaps = predict_heatmaps(model, val_frames, input_size)
        jitter_heatmaps = [
            predict_heatmaps(model, f, input_size) for f in jitter_frames
        ]
        scale = ALIGNED_FRAME_SIZE / val_heatmaps.shape[-1]
        for window in decode_windows:
            predicted = decode_heatmaps(val_heatmaps, window)[0].numpy() * scale
            error = np.linalg.norm(predicted - val_points, axis=-1)
            error = error[~np.isnan(error)]
            jitter = np.mean(
                [
                    np.sqrt(
                        np.mean(
                            np.diff(
                                decode_heatmaps(h, window)[0].numpy() * scale,
                                n=2,
                                axis=0,
                            )
                            ** 2
                        )
                    )
                    for h in jitter_heatmaps
                ]
            )
            print(
                f"{name:18s} in{input_size} h{head_channels} w{window} | "
                f"err mean {np.mean(error):5.2f} median {np.median(error):5.2f} "
                f"p90 {np.percentile(error, 90):5.2f} | jitter {jitter:5.2f}",
                flush=True,
            )


if __name__ == "__main__":
    tyro.cli(main)
