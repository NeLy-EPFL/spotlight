import numpy as np
import torch

from spotlight.postprocessing.pose2d.constants import INPUT_SIZE
from spotlight.postprocessing.pose2d.dataset import points_to_heatmaps
from spotlight.postprocessing.pose2d.decode import (
    RealtimePoseModel,
    decode_heatmaps,
)
from spotlight.postprocessing.pose2d.model import RepVGGPoseModel


def test_decode_recovers_subpixel_gaussian_centers():
    rng = np.random.default_rng(0)
    centers = rng.uniform(5, 55, size=(37, 2)).astype(np.float32)
    heatmaps = torch.from_numpy(points_to_heatmaps(centers, 60, sigma=1.0))[None]

    argmax_points, _ = decode_heatmaps(heatmaps, window=1)
    subpixel_points, scores = decode_heatmaps(heatmaps, window=5)

    np.testing.assert_allclose(argmax_points[0], np.round(centers), atol=1e-4)
    np.testing.assert_allclose(subpixel_points[0], centers, atol=0.05)
    assert torch.all(scores > 0.6)


def test_decode_falls_back_to_argmax_without_positive_mass():
    heatmaps = torch.full((1, 2, 60, 60), -1.0)
    heatmaps[0, 0, 10, 20] = -0.5
    heatmaps[0, 1, 30, 40] = 0.0

    points, scores = decode_heatmaps(heatmaps, window=5)

    torch.testing.assert_close(points[0], torch.tensor([[20.0, 10.0], [40.0, 30.0]]))
    torch.testing.assert_close(scores[0], torch.tensor([-0.5, 0.0]))


def test_realtime_model_matches_reference_pipeline():
    torch.manual_seed(0)
    reference = RepVGGPoseModel(37, pretrained_backbone=False).eval()
    realtime = RealtimePoseModel(reference, INPUT_SIZE).eval()
    frames = torch.randint(0, 256, (2, 1, INPUT_SIZE, INPUT_SIZE), dtype=torch.uint8)

    with torch.no_grad():
        reference_heatmaps = reference(frames.repeat(1, 3, 1, 1).float() / 255.0)
        heatmaps = realtime.pose_model(frames.float() / 255.0)
        output = realtime(frames)
    # Compares heatmaps rather than decoded points: with random weights, the
    # heatmaps are nearly flat, so float rounding can flip near-tied argmaxes.
    torch.testing.assert_close(heatmaps, reference_heatmaps, atol=1e-4, rtol=1e-4)

    points, scores = decode_heatmaps(heatmaps)
    scale = INPUT_SIZE / heatmaps.shape[-1]
    torch.testing.assert_close(output[..., :2], points * scale)
    torch.testing.assert_close(output[..., 2], scores)
