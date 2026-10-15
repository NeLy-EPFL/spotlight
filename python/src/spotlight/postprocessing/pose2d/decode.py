"""Sub-pixel heatmap decoding, and an end-to-end real-time model wrapper.

A plain argmax snaps every keypoint to the heatmap grid (7.5px at the
450px model input, 15px in the 900px aligned frame), so predictions jump by
a full grid step whenever a peak crosses a cell boundary. Training targets
are Gaussians centered at continuous positions (see
`dataset.points_to_heatmaps`), so the network's peaks already carry the
sub-pixel position; `decode_heatmaps` recovers it with a local soft-argmax
around the argmax.

On the pose2d model's held-out labels, a 5x5 window lowers mean keypoint error
from 7.2 to 5.9px (aligned crop) and frame-to-frame jitter by about 40%.

Everything here is plain tensor ops with static shapes (no Python loops over
data, no gathers), so it exports to ONNX and builds into a TensorRT engine
as part of the model graph.
"""

import torch
import torch.nn.functional as F
from torch import nn

from spotlight.postprocessing.pose2d.constants import INPUT_SIZE
from spotlight.postprocessing.pose2d.model import (
    RepVGGPoseModel,
    import_timm,
)

DEFAULT_DECODE_WINDOW = 5


def decode_heatmaps(
    heatmaps: torch.Tensor, window: int = DEFAULT_DECODE_WINDOW
) -> tuple[torch.Tensor, torch.Tensor]:
    """Per-keypoint sub-pixel peak location and peak value.

    Takes the heatmap-weighted centroid of a `window`x`window` neighborhood
    of each keypoint's argmax (negative values clipped to zero), or the
    argmax itself if that neighborhood has no positive value. `window=1` is
    a plain argmax. Always computed in float32, even for fp16
    heatmaps: fp16 can't resolve sub-pixel positions in a large frame (its
    spacing is 0.5 between 512 and 1024), and decoding is a negligible
    fraction of the model's cost.

    Args:
        heatmaps: `(n, n_keypoints, h, w)`.
        window: Odd side length of the neighborhood, in heatmap pixels.

    Returns:
        points: `(n, n_keypoints, 2)` (x, y), in heatmap pixel coordinates,
            float32.
        scores: `(n, n_keypoints)`, each heatmap's peak value, float32.
    """
    if window < 1 or window % 2 == 0:
        raise ValueError(f"window must be a positive odd integer, got {window}")
    heatmaps = heatmaps.float()
    h, w = heatmaps.shape[-2:]
    scores, flat_idx = heatmaps.flatten(2).max(dim=2)
    # Float division (not integer ops) keeps the exported graph TensorRT-friendly.
    flat_idx = flat_idx.float()
    peak_y = torch.floor(flat_idx / w)
    peak_x = flat_idx - peak_y * w

    xs = torch.arange(w, dtype=torch.float32, device=heatmaps.device)
    ys = torch.arange(h, dtype=torch.float32, device=heatmaps.device)
    radius = window // 2
    mask_x = ((xs - peak_x[..., None]).abs() <= radius).float()
    mask_y = ((ys - peak_y[..., None]).abs() <= radius).float()
    weights = heatmaps.clamp(min=0) * mask_y[..., :, None] * mask_x[..., None, :]

    total = weights.sum(dim=(2, 3))
    has_mass = total > 0
    # The clamp only avoids 0/0 where `has_mass` is False. A plain small
    # constant, not `finfo.tiny`: TensorRT 11.4 fails to build an engine with a
    # float32 clamp to 1.2e-38 ("Unexpected exception stof").
    total = total.clamp(min=1e-12)
    x = torch.where(has_mass, (weights.sum(dim=2) * xs).sum(dim=-1) / total, peak_x)
    y = torch.where(has_mass, (weights.sum(dim=3) * ys).sum(dim=-1) / total, peak_y)
    return torch.stack([x, y], dim=-1), scores


class RealtimePoseModel(nn.Module):
    """`RepVGGPoseModel` plus pre/postprocessing, as one exportable graph:
    uint8 single-channel frames in, `(x, y, score)` per keypoint out.

    Compared to running `RepVGGPoseModel` and decoding on the host, this:
    - takes the grayscale frame directly, folding the stem conv's three
      (always identical) input channels into one, which is exact;
    - does the uint8-to-float conversion, scaling, and resizing to
      `model_input_size` in-graph;
    - decodes in-graph (`decode_heatmaps`), so the output is
      `(n, n_keypoints, 3)` instead of full heatmaps.
    """

    def __init__(
        self,
        pose_model: RepVGGPoseModel,
        frame_size: int = INPUT_SIZE,
        decode_window: int = DEFAULT_DECODE_WINDOW,
        model_input_size: int = INPUT_SIZE,
    ) -> None:
        """
        Args:
            pose_model: Trained model with weights loaded. A reparameterized
                (RepVGG branch-fused) copy is used; `pose_model` itself is
                left unchanged.
            frame_size: Side length of the square input frames; resized to
                `model_input_size` in-graph if different. Output coordinates
                are in this frame's pixels.
            decode_window: See `decode_heatmaps`.
            model_input_size: Input side length `pose_model` was trained at.
        """
        super().__init__()
        self.pose_model = import_timm().utils.reparameterize_model(pose_model.eval())
        _fold_stem_to_single_channel(self.pose_model)
        self.frame_size = frame_size
        self.decode_window = decode_window
        self.model_input_size = model_input_size

    def forward(self, frames: torch.Tensor) -> torch.Tensor:
        """
        Args:
            frames: `(n, 1, frame_size, frame_size)` uint8.

        Returns:
            `(n, n_keypoints, 3)` float32: x, y in `frame_size` pixels, and
            peak score.
        """
        dtype = self.pose_model.head.head.weight.dtype
        x = frames.to(dtype) / 255.0
        size = self.model_input_size
        if self.frame_size != size:
            x = F.interpolate(
                x, size=(size, size), mode="bilinear", align_corners=False
            )
        heatmaps = self.pose_model(x)
        points, scores = decode_heatmaps(heatmaps, self.decode_window)
        points = points * (self.frame_size / heatmaps.shape[-1])
        return torch.cat([points, scores[..., None]], dim=-1)


def _fold_stem_to_single_channel(model: RepVGGPoseModel) -> None:
    """Replaces the (reparameterized) stem conv with an equivalent
    single-input-channel conv: the model is always fed one grayscale channel
    repeated three times, so summing the weights over input channels gives
    identical outputs from a third of the input data.
    """
    stem = model.backbone.stem.reparam_conv
    folded = nn.Conv2d(
        1,
        stem.out_channels,
        stem.kernel_size,
        stride=stem.stride,
        padding=stem.padding,
        bias=stem.bias is not None,
    )
    with torch.no_grad():
        folded.weight.copy_(stem.weight.sum(dim=1, keepdim=True))
        if stem.bias is not None:
            folded.bias.copy_(stem.bias)
    model.backbone.stem.reparam_conv = folded
