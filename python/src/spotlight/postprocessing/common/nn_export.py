"""Helper for exporting a trained model using the naming convention
`<output_stem>.<precision>.<suffix>`, where `<precision>` is `fp16` or `fp32`
and `<suffix>` is `pt`, `torchscript.pt`, or `onnx`.
"""

import copy
from pathlib import Path

import torch
from loguru import logger
from torch import nn

from spotlight.postprocessing.pose2d.io_utils import check_output_path


def export_neural_network_model(
    model_fp32: nn.Module,
    checkpoint_path: Path,
    output_stem: Path,
    dummy_input_shape: tuple[int, ...],
    onnx_output_names: list[str],
    override: bool,
    input_dtype: torch.dtype | None = None,
    also_fp32: bool = False,
    save_state_dict: bool = True,
) -> None:
    """Exports `model_fp32` to a plain fp16 `state_dict`, fp16 TorchScript,
    and fp16 ONNX (plus fp32 TorchScript and ONNX with `also_fp32`).

    Saves `<output_stem>.fp16.pt`, `<output_stem>.fp16.torchscript.pt`, and
    `<output_stem>.fp16.onnx`. `<output_stem>.fp16.pt` is this project's own
    runtime format (see `behavior._load_localization_model` and
    `pose2d.model.load_pose_model`): a plain `state_dict`, loadable only with
    `model_fp32`'s own class already defined and instantiated. `<output_stem>.fp16.torchscript.
    pt` is self-contained (loadable via `torch.jit.load`, no model class
    needed), for a different codebase's own PyTorch inference code.
    `<output_stem>.fp16.onnx` is for running outside of PyTorch entirely.

    Args:
        model_fp32: Trained model, already `eval()`'d and otherwise ready
            to run (e.g. RepVGG-reparameterized), at fp32.
        checkpoint_path: Where `model_fp32`'s weights came from, for logging.
        output_stem: Base path (no extension), e.g. `checkpoint_dir / "best"`.
        dummy_input_shape: Shape for `torch.jit.trace`/`torch.onnx.export`'s
            example input, e.g. `(1, 3, height, width)`.
        onnx_output_names: `torch.onnx.export`'s `output_names`.
        override: If True, overwrite any output file that already exists.
        input_dtype: Dtype of the example input, if fixed regardless of
            precision (e.g. `torch.uint8` for a model that takes raw frames).
            By default, it matches each export's precision.
        also_fp32: If True, also export fp32 TorchScript and ONNX
            (`<output_stem>.fp32.torchscript.pt`, `<output_stem>.fp32.onnx`),
            e.g. as a reference for a TensorRT engine's accuracy.
        save_state_dict: If False, skip `<output_stem>.fp16.pt` (e.g. for a
            wrapper model that the runtime never loads as a `state_dict`).
    """
    precisions = ["fp32", "fp16"] if also_fp32 else ["fp16"]
    plain_path = output_stem.with_name(f"{output_stem.name}.fp16.pt")
    output_paths = [plain_path] if save_state_dict else []
    for precision in precisions:
        for suffix in ("torchscript.pt", "onnx"):
            output_paths.append(
                output_stem.with_name(f"{output_stem.name}.{precision}.{suffix}")
            )
    for path in output_paths:
        check_output_path(path, override)
        path.parent.mkdir(parents=True, exist_ok=True)

    if save_state_dict:
        # Non-floating buffers (e.g. BatchNorm's `num_batches_tracked`) are left
        # as-is; halving an integer tensor would corrupt it.
        half_state_dict = {
            k: v.half() if v.is_floating_point() else v
            for k, v in model_fp32.state_dict().items()
        }
        torch.save(half_state_dict, plain_path)
        logger.info(
            f"Exported {checkpoint_path} -> {plain_path} (plain fp16 state_dict)"
        )

    # `torch.jit.trace` (unlike `torch.jit.script`) records the literal
    # tensor ops seen for one concrete example run, so anything a traced
    # model computes from `some_tensor.device` (e.g. a coordinate grid
    # built fresh each call) gets baked in as a constant tied to whatever
    # device tracing happened on: `.to()`/`map_location` on the loaded
    # module can't undo that afterward. Tracing on the real deployment
    # device (GPU, this project's own tuned/expected path) avoids that
    # trap for the common case; a model like this run purely on CPU would
    # need its own separate CPU-traced export instead.
    device = "cuda" if torch.cuda.is_available() else "cpu"
    for precision in precisions:
        dtype = torch.float16 if precision == "fp16" else torch.float32
        # Casts a copy, so `model_fp32` stays fp32 for the next precision.
        model = copy.deepcopy(model_fp32).to(device=device, dtype=dtype)
        dummy_input = torch.zeros(
            *dummy_input_shape, dtype=input_dtype or dtype, device=device
        )
        stem = f"{output_stem.name}.{precision}"

        torchscript_path = output_stem.with_name(f"{stem}.torchscript.pt")
        with torch.no_grad():
            traced = torch.jit.trace(model, dummy_input)
        traced.save(str(torchscript_path))
        logger.info(
            f"Exported {checkpoint_path} -> {torchscript_path} "
            f"(TorchScript, {precision})"
        )

        onnx_path = output_stem.with_name(f"{stem}.onnx")
        torch.onnx.export(
            model,
            dummy_input,
            str(onnx_path),
            input_names=["image"],
            output_names=onnx_output_names,
            # Positional, so it works whatever `forward`'s argument is named.
            dynamic_shapes=({0: torch.export.Dim("batch")},),
            external_data=False,
        )
        logger.info(f"Exported {checkpoint_path} -> {onnx_path} (ONNX, {precision})")
