"""Exports a trained pose2d checkpoint to a plain fp16 `state_dict`
checkpoint (`*.fp16.pt`, this project's own runtime format, see
`behavior._load_pose2d_model`), fp16 TorchScript (`*.fp16.torchscript.pt`,
for loading in a different codebase's own PyTorch inference code without
that codebase needing this project's `RepVGGPoseModel` class at all), and
fp16 ONNX (`*.fp16.onnx`, for running outside of PyTorch entirely, e.g. in
a real-time application). Mirrors `localization.export`'s role.

Fuses RepVGG's multi-branch train-time blocks into a single conv per block
first (`timm.utils.reparameterize_model`), the whole point of RepVGG's
design: a plain conv stack at inference time, no branches to pay for.

`export_realtime_checkpoint` exports `decode.RealtimePoseModel` instead (e.g.
for a TensorRT engine): uint8 single-channel frames in, sub-pixel decoded
`(n, n_keypoints, 3)` x/y/score out, with all pre/postprocessing in-graph.
"""

from pathlib import Path

import torch

from spotlight.postprocessing.common import export_neural_network_model
from spotlight.postprocessing.pose2d.constants import INPUT_SIZE
from spotlight.postprocessing.pose2d.decode import (
    DEFAULT_DECODE_WINDOW,
    RealtimePoseModel,
)
from spotlight.postprocessing.pose2d.model import import_timm, load_pose_model


def export_checkpoint(
    checkpoint_path: Path,
    output_stem: Path,
    override: bool = False,
    input_size: int = INPUT_SIZE,
    also_fp32: bool = False,
) -> None:
    """Export a trained checkpoint to a plain fp16 `state_dict`, fp16
    TorchScript, and fp16 ONNX.

    Args:
        checkpoint_path: Trained `RepVGGPoseModel` state dict.
        output_stem: Base path (no extension) for the exported files, e.g.
            `bulk_data/.../best`; saves `<output_stem>.fp16.pt`,
            `<output_stem>.fp16.torchscript.pt`, and `<output_stem>.fp16.onnx`.
            Aborts if any already exists, unless `override` is set.
        override: If True, overwrite existing output files.
        input_size: Model input side length the checkpoint was trained at.
        also_fp32: If True, also export fp32 TorchScript and ONNX.
    """
    model = load_pose_model(checkpoint_path)
    model = import_timm().utils.reparameterize_model(model)
    export_neural_network_model(
        model_fp32=model,
        checkpoint_path=checkpoint_path,
        output_stem=output_stem,
        dummy_input_shape=(1, 3, input_size, input_size),
        onnx_output_names=["heatmaps"],
        override=override,
        also_fp32=also_fp32,
    )


def export_realtime_checkpoint(
    checkpoint_path: Path,
    output_stem: Path,
    frame_size: int,
    override: bool = False,
    input_size: int = INPUT_SIZE,
    decode_window: int = DEFAULT_DECODE_WINDOW,
    also_fp32: bool = False,
) -> None:
    """Export a trained checkpoint wrapped in `decode.RealtimePoseModel` to
    fp16 TorchScript and ONNX (no `state_dict`: the runtime loads the bare
    model's, see `export_checkpoint`).

    Args:
        checkpoint_path: Trained `RepVGGPoseModel` state dict.
        output_stem: Base path (no extension) for the exported files, e.g.
            `bulk_data/.../best.realtime900`.
        frame_size: Side length of the square uint8 input frames (resized to
            `input_size` in-graph if different).
        override: If True, overwrite existing output files.
        input_size: Model input side length the checkpoint was trained at.
        decode_window: See `decode.decode_heatmaps`.
        also_fp32: If True, also export fp32 TorchScript and ONNX.
    """
    model = RealtimePoseModel(
        load_pose_model(checkpoint_path), frame_size, decode_window, input_size
    ).eval()
    export_neural_network_model(
        model_fp32=model,
        checkpoint_path=checkpoint_path,
        output_stem=output_stem,
        dummy_input_shape=(1, 1, frame_size, frame_size),
        onnx_output_names=["keypoints"],
        override=override,
        input_dtype=torch.uint8,
        also_fp32=also_fp32,
        save_state_dict=False,
    )
