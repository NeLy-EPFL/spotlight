"""RepVGG-A0 backbone (via `timm`) with a heatmap regression head, for
37-keypoint pose estimation on 450x450 aligned-domain crops.

RepVGG's multi-branch train-time blocks fuse into a single conv per block
for inference; see `export_model.py`, which calls `timm.utils.reparameterize_model`
on a trained checkpoint before exporting.
"""

import warnings
from pathlib import Path

import torch
from torch import nn

from spotlight.postprocessing.pose2d.constants import N_KEYPOINTS


def import_timm():
    """Imports `timm`, suppressing a harmless warning from its `wandb`
    optional dependency: `timm.utils.summary` imports `wandb` unconditionally
    (we never call the logging utilities that need it), and `wandb`'s own
    pydantic models trip an unrelated pydantic-version compatibility warning.
    """
    with warnings.catch_warnings():
        warnings.filterwarnings(
            "ignore", message=r".*was provided to the `Field\(\)` function.*"
        )
        import timm

    return timm


class HeatmapHead(nn.Module):
    """Upsamples the backbone's feature map to a per-keypoint heatmap."""

    def __init__(self, in_channels: int, n_keypoints: int, channels: int = 256) -> None:
        super().__init__()
        self.deconv = nn.Sequential(
            nn.ConvTranspose2d(
                in_channels, channels, kernel_size=4, stride=2, padding=1
            ),
            nn.BatchNorm2d(channels),
            nn.ReLU(inplace=True),
            nn.ConvTranspose2d(channels, channels, kernel_size=4, stride=2, padding=1),
            nn.BatchNorm2d(channels),
            nn.ReLU(inplace=True),
        )
        self.head = nn.Conv2d(channels, n_keypoints, kernel_size=1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.head(self.deconv(x))


class RepVGGPoseModel(nn.Module):
    """RepVGG-A0 backbone (32x downsample) + a 4x-upsampling heatmap head,
    so output heatmaps are at roughly 1/8 of the input resolution (e.g.
    450x450 input -> 60x60 heatmaps: the backbone rounds 450/32 up to 15x15,
    then upsamples 4x). See `decode.decode_heatmaps` for reading out points.
    """

    def __init__(
        self,
        n_keypoints: int = N_KEYPOINTS,
        pretrained_backbone: bool = True,
        head_channels: int = 256,
    ) -> None:
        super().__init__()
        timm = import_timm()

        self.backbone = timm.create_model(
            "repvgg_a0",
            pretrained=pretrained_backbone,
            features_only=True,
            out_indices=(-1,),
        )
        out_channels = self.backbone.feature_info.channels()[-1]
        self.head = HeatmapHead(out_channels, n_keypoints, head_channels)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        features = self.backbone(x)[-1]
        return self.head(features)


def head_shape(state_dict: dict[str, torch.Tensor]) -> tuple[int, int]:
    """Returns `(n_keypoints, head_channels)` of a `RepVGGPoseModel` state dict
    (training-time or reparameterized), read from the shape of its final 1x1
    conv.
    """
    n_keypoints, head_channels, _, _ = state_dict["head.head.weight"].shape
    return n_keypoints, head_channels


def load_pose_model(checkpoint_path: Path, device: str = "cpu") -> RepVGGPoseModel:
    """Loads a training-time `RepVGGPoseModel` state dict (e.g. `train.py`'s
    `best.fp32.pt`) into a model of matching shape (see `head_shape`), in
    eval mode on `device`. For the reparameterized fp16 runtime checkpoints,
    see `behavior._load_pose2d_model`.
    """
    state_dict = torch.load(checkpoint_path, map_location=device)
    n_keypoints, head_channels = head_shape(state_dict)
    model = RepVGGPoseModel(
        n_keypoints, pretrained_backbone=False, head_channels=head_channels
    )
    model.load_state_dict(state_dict)
    return model.to(device).eval()
