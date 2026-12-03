"""End-to-end smoke tests for the `postprocess-recording` CLI: run the real
pipeline (subprocess, exactly as a user would invoke it) over a tiny
30-frame fixture (see `conftest.mini_recording_dir`) and check the outputs
it's supposed to produce actually exist and look sane. Not a substitute for
inspecting a real recording's output by eye, just a fast guard against the
pipeline crashing or silently producing empty/malformed files.
"""

import subprocess
import sys
from pathlib import Path

import cv2
import h5py
import numpy as np
import pandas as pd
import pytest
import yaml

N_FRAMES = 30  # frames 0-27 (10 raw files x 3), see conftest.mini_recording_dir
SYNC_RATIO = 6  # muscle_sync_ratio in the fixture's experiment_parameters.yaml
N_MUSCLE_FRAMES = N_FRAMES // SYNC_RATIO
MUSCLE_SHAPE = (256, 320)  # (height, width) of the synthetic muscle frames
BEHAVIOR_SHAPE = (1984, 1472)


def run_postprocess(
    recording_dir: Path, *extra_args: str, muscle_mode: str = "off"
) -> subprocess.CompletedProcess:
    return subprocess.run(
        [
            sys.executable,
            "-m",
            "spotlight.postprocessing.cli.postprocess_recording",
            str(recording_dir),
            "--overwrite",
            "--muscle.mode",
            muscle_mode,
            *extra_args,
        ],
        capture_output=True,
        text=True,
    )


def assert_valid_alignment_transforms(h5_path: Path) -> None:
    with h5py.File(h5_path) as f:
        assert f["transform_matrices"].shape == (N_FRAMES, 2, 3)
        assert f["keypoints_xy_post_alignment"].shape == (N_FRAMES, 3, 2)
        assert not np.isnan(f["transform_matrices"][:]).any()


def assert_nonempty_video(video_path: Path) -> None:
    assert video_path.is_file()
    assert video_path.stat().st_size > 0


def test_smoke_no_muscle(mini_recording_dir: Path) -> None:
    """Base pipeline (aligned video only, muscle explicitly off) completes
    and writes the expected outputs."""
    result = run_postprocess(mini_recording_dir)
    assert result.returncode == 0, result.stderr

    postprocessed_dir = mini_recording_dir / "postprocessed"
    assert_nonempty_video(postprocessed_dir / "aligned_behavior_video.mp4")
    assert not (postprocessed_dir / "fullsize_behavior_video.mp4").exists()
    assert not (postprocessed_dir / "aligned_calcium_images.h5").exists()
    assert_valid_alignment_transforms(
        postprocessed_dir / "behavior_alignment_transforms.h5"
    )
    assert_nonempty_video(postprocessed_dir / "summary_video.mp4")


def test_smoke_alignment_both(mini_recording_dir: Path) -> None:
    """`--alignment.mode both` produces both the aligned and full-size
    behavior videos, still with muscle off."""
    result = run_postprocess(mini_recording_dir, "--alignment.mode", "both")
    assert result.returncode == 0, result.stderr

    postprocessed_dir = mini_recording_dir / "postprocessed"
    assert_nonempty_video(postprocessed_dir / "aligned_behavior_video.mp4")
    assert_nonempty_video(postprocessed_dir / "fullsize_behavior_video.mp4")
    assert_valid_alignment_transforms(
        postprocessed_dir / "behavior_alignment_transforms.h5"
    )
    assert_nonempty_video(postprocessed_dir / "summary_video.mp4")


@pytest.mark.parametrize("bad_mode", ["fullsize"])
def test_pose2d_requires_aligned_output(
    mini_recording_dir: Path, bad_mode: str
) -> None:
    """`--pose2d.enabled` with `--alignment.mode fullsize` is rejected by
    upfront validation (see `_validate_inputs`), not a late crash."""
    result = run_postprocess(
        mini_recording_dir, "--alignment.mode", bad_mode, "--pose2d.enabled"
    )
    assert result.returncode != 0
    assert "--pose2d.enabled requires" in result.stderr


def add_synthetic_muscle_data(recording_dir: Path) -> None:
    """Add synthetic calcium/fiducial frame pairs, their timing CSVs, the
    muscle camera ROIs, and a homography calibration to a recording."""
    rng = np.random.default_rng(0)
    muscle_dir = recording_dir / "muscle_images"
    muscle_dir.mkdir()
    period_us = round(SYNC_RATIO / 396 * 1e6)
    for i in range(N_MUSCLE_FRAMES):
        stem = f"muscle_frame_{i:09d}"
        for camera in ("calcium", "fiducial"):
            image = rng.integers(1000, 3000, MUSCLE_SHAPE, dtype=np.uint16)
            cv2.imwrite(str(muscle_dir / f"{stem}_{camera}.tif"), image)
        acquired_time_us = 1_000_000 + i * period_us
        pd.DataFrame(
            {
                "frame_id": [i, i],
                "camera": ["calcium", "fiducial"],
                "acquired_time_us": [acquired_time_us] * 2,
                "received_time_us": [acquired_time_us + 1000] * 2,
            }
        ).to_csv(muscle_dir / f"{stem}.csv", index=False)

    rois = {
        camera: {"x": 0, "y": 0, "width": MUSCLE_SHAPE[1], "height": MUSCLE_SHAPE[0]}
        for camera in ("calcium", "fiducial")
    }
    metadata_dir = recording_dir / "metadata"
    (metadata_dir / "muscle_camera_roi.yaml").write_text(yaml.safe_dump(rois))
    calcium_to_behavior = np.diag(
        [BEHAVIOR_SHAPE[1] / MUSCLE_SHAPE[1], BEHAVIOR_SHAPE[0] / MUSCLE_SHAPE[0], 1]
    )
    homography = {
        "calcium_to_behavior": {"matrix": calcium_to_behavior.tolist()},
        "behavior_to_calcium": {"matrix": np.linalg.inv(calcium_to_behavior).tolist()},
        "fiducial_to_calcium": {"matrix": np.eye(3).tolist()},
        "calcium_to_fiducial": {"matrix": np.eye(3).tolist()},
        "metadata": {"muscle_camera_roi": rois},
    }
    (metadata_dir / "homography_parameters.yaml").write_text(yaml.safe_dump(homography))


@pytest.mark.parametrize(
    ("alignment_mode", "frame_shape"),
    [("aligned", (900, 900)), ("fullsize", BEHAVIOR_SHAPE)],
)
def test_smoke_with_muscle(
    mini_recording_dir: Path, alignment_mode: str, frame_shape: tuple[int, int]
) -> None:
    """With two-camera muscle data, both cameras' frames are warped into
    their own H5 files, one frame per muscle frame, and overlay samples are
    saved."""
    add_synthetic_muscle_data(mini_recording_dir)
    result = run_postprocess(
        mini_recording_dir,
        "--alignment.mode",
        alignment_mode,
        "--muscle.orphan-frames",
        "0",
        muscle_mode="on",
    )
    assert result.returncode == 0, result.stderr

    postprocessed_dir = mini_recording_dir / "postprocessed"
    for camera in ("calcium", "fiducial"):
        name = f"{alignment_mode}_{camera}_images"
        with h5py.File(postprocessed_dir / f"{name}.h5") as f:
            assert f[name].shape == (N_MUSCLE_FRAMES, *frame_shape)
            assert f[name][:].any()
    metadata = pd.read_csv(postprocessed_dir / "muscle_frames_metadata.csv")
    assert len(metadata) == N_MUSCLE_FRAMES
    # The default 10 overlay samples cover all 5 muscle frames
    for overlay in ("muscle_behavior", "calcium_fiducial"):
        samples_dir = postprocessed_dir / f"{alignment_mode}_{overlay}_overlay_samples"
        assert len(list(samples_dir.glob("*.jpg"))) == N_MUSCLE_FRAMES
    assert "differ from the ones the homography" not in result.stderr
    assert_nonempty_video(postprocessed_dir / "summary_video.mp4")
