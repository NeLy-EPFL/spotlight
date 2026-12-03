#!/usr/bin/env python
"""Narrows a trained checkpoint's heatmap head (`model.HeatmapHead`) to fewer
channels, as a warm start for fine-tuning a cheaper model (`train.py
--init-checkpoint-path <output>`), which converges far
faster than training a narrower head from scratch on the few hand labels.

Keeps, per deconv layer, the `head_channels` output channels with the
largest BatchNorm scale `|gamma|` (a channel's BatchNorm output is
`gamma * normalized + beta`, so small-`|gamma|` channels contribute little
beyond a near-constant), and slices the next layer's input channels to
match. The backbone is copied unchanged.

Usage:
    python scripts/postprocessing/model_training/pose2d/prune_head.py \\
        --checkpoint-path bulk_data/.../iter2b/best.pt \\
        --output-path bulk_data/.../iter2b/best.head128_init.pt \\
        --head-channels 128
"""

from pathlib import Path

import torch
import tyro
from loguru import logger


def main(
    checkpoint_path: Path,
    output_path: Path,
    head_channels: int,
    override: bool = False,
) -> None:
    """Write a copy of `checkpoint_path` with a `head_channels`-wide head.

    Args:
        checkpoint_path: Trained `RepVGGPoseModel` state dict.
        output_path: Where to save the narrowed state dict.
        head_channels: Channels to keep in each of the head's deconv layers.
        override: If True, overwrite `output_path` if it exists.
    """
    if output_path.exists() and not override:
        raise SystemExit(f"{output_path} exists; pass --override to overwrite")
    state = torch.load(checkpoint_path, map_location="cpu")

    # Each (deconv, batchnorm) pair's output channels feed the next layer's
    # input channels: deconv 0 -> deconv 3 -> 1x1 `head.head` conv.
    # ConvTranspose2d weights are (in, out, kh, kw); Conv2d's are (out, in, ...).
    kept_in = None
    for deconv, bn in (
        ("head.deconv.0", "head.deconv.1"),
        ("head.deconv.3", "head.deconv.4"),
    ):
        gamma = state[f"{bn}.weight"]
        kept = gamma.abs().argsort(descending=True)[:head_channels].sort().values
        logger.info(
            f"{deconv}: keeping {head_channels}/{len(gamma)} channels, "
            f"{gamma[kept].abs().sum() / gamma.abs().sum():.1%} of total |gamma|"
        )
        weight = state[f"{deconv}.weight"]
        if kept_in is not None:
            weight = weight[kept_in]
        state[f"{deconv}.weight"] = weight[:, kept].clone()
        state[f"{deconv}.bias"] = state[f"{deconv}.bias"][kept].clone()
        for name in ("weight", "bias", "running_mean", "running_var"):
            state[f"{bn}.{name}"] = state[f"{bn}.{name}"][kept].clone()
        kept_in = kept
    state["head.head.weight"] = state["head.head.weight"][:, kept_in].clone()

    output_path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(state, output_path)
    logger.info(f"Saved to {output_path}")


if __name__ == "__main__":
    tyro.cli(main)
