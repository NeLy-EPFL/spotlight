#!/usr/bin/env python
"""Exports a trained pose2d checkpoint (see `pose2d.export`): by default the
bare heatmap model as a plain fp16 `state_dict` (the format
`postprocess-recording` loads), TorchScript, and ONNX; with `--realtime`,
`decode.RealtimePoseModel` (uint8 frames in, sub-pixel keypoints out, e.g.
for a TensorRT engine) as TorchScript and ONNX.

`train.py` already exports its own `best`/`last` checkpoints the default
way; this is for other variants, e.g. realtime graphs at several frame sizes.

Usage:
    python scripts/postprocessing/model_training/pose2d/export_model.py \\
        --checkpoint-path bulk_data/.../best.fp32.pt \\
        --output-stem bulk_data/.../best
    python scripts/postprocessing/model_training/pose2d/export_model.py \\
        --realtime --frame-size 900 \\
        --checkpoint-path bulk_data/.../best.fp32.pt \\
        --output-stem bulk_data/.../best.realtime900
"""

from pathlib import Path

import tyro

from spotlight.postprocessing.pose2d.constants import INPUT_SIZE
from spotlight.postprocessing.pose2d.decode import DEFAULT_DECODE_WINDOW
from spotlight.postprocessing.pose2d.export import (
    export_checkpoint,
    export_realtime_checkpoint,
)


def main(
    checkpoint_path: Path,
    output_stem: Path,
    override: bool = False,
    realtime: bool = False,
    frame_size: int = INPUT_SIZE,
    decode_window: int = DEFAULT_DECODE_WINDOW,
    input_size: int = INPUT_SIZE,
    also_fp32: bool = False,
) -> None:
    """Export a trained checkpoint.

    Args:
        checkpoint_path: Trained `RepVGGPoseModel` state dict.
        output_stem: Base path (no extension) for the exported files, e.g.
            `bulk_data/.../best`. Aborts if any output already exists, unless
            `override` is set.
        override: If True, overwrite existing output files.
        realtime: If True, export `RealtimePoseModel` (see module docstring)
            instead of the bare heatmap model.
        frame_size: With `realtime`, side length of the square uint8 input
            frames (resized to `input_size` in-graph if different).
        decode_window: With `realtime`, see `decode.decode_heatmaps`.
        input_size: Model input side length the checkpoint was trained at
            (see `train.py`).
        also_fp32: If True, also export fp32 TorchScript and ONNX, e.g. as a
            reference for a TensorRT engine's accuracy.
    """
    if realtime:
        export_realtime_checkpoint(
            checkpoint_path,
            output_stem,
            frame_size,
            override=override,
            input_size=input_size,
            decode_window=decode_window,
            also_fp32=also_fp32,
        )
    else:
        export_checkpoint(
            checkpoint_path,
            output_stem,
            override=override,
            input_size=input_size,
            also_fp32=also_fp32,
        )


if __name__ == "__main__":
    tyro.cli(main)
