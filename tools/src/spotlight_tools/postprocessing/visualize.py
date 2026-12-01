"""
Visualization utilities for post-processed recordings:

generate_summary_video
    Compose an MP4 showing behavior frames, optional 2-D pose skeleton,
    and optional muscle frames side-by-side.
generate_overlay_samples
    Save a set of PNG overlay images showing muscle warped onto behavior
    for random subsets of frames (useful for visual QC).
generate_calcium_fiducial_overlay_samples
    Save the same subset of frames as overlays of the warped calcium and
    fiducial frames (QC of the fiducial-to-calcium homography).
visualize_stage_trajectory
    Plot the XY stage path over the recording as a coloured line.
draw_2dpose_on_single_frame
    Draw SLEAP keypoints and limbs on a single frame array.
"""

import logging
import numpy as np
import pandas as pd
import cv2
import matplotlib.pyplot as plt
import h5py
from tempfile import TemporaryDirectory
from matplotlib.figure import Figure
from matplotlib.axes import Axes
from matplotlib.colors import Normalize
from matplotlib.collections import LineCollection
from matplotlib import colormaps
from pathlib import Path
from joblib import Parallel, delayed

from spotlight_tools.common.video import get_video_info, get_video_writer
from spotlight_tools.postprocessing.io import find_files_per_frame_by_suffix
from spotlight_tools.postprocessing.muscle import (
    get_behavior_muscle_sync_ratio,
)


def _nearest_muscle_frameid(behavior_frameid, corr_behavior_ids, muscle_frame_ids):
    """Muscle frame whose corresponding behavior frame is nearest ``behavior_frameid``.

    ``corr_behavior_ids`` are the muscle metadata's drop-aware
    corresponding_behavior_frame_id values (sorted ascending) and ``muscle_frame_ids``
    the matching muscle ids. Using these anchors rather than ``behavior_frameid //
    sync_ratio`` keeps the mapping correct across mid-recording dropped muscle frames.
    """
    pos = int(np.searchsorted(corr_behavior_ids, behavior_frameid))
    if pos <= 0:
        j = 0
    elif pos >= len(corr_behavior_ids):
        j = len(corr_behavior_ids) - 1
    elif (corr_behavior_ids[pos] - behavior_frameid) < (
        behavior_frameid - corr_behavior_ids[pos - 1]
    ):
        j = pos
    else:
        j = pos - 1
    return int(muscle_frame_ids[j])


def visualize_stage_trajectory(
    behavior_frame_metadata_path: Path, output_path: Path | None = None
) -> tuple[Figure, Axes]:
    """Create a matplotlib figure showing the XY trajectory of the stage.

    The trajectory is colored by time (seconds) starting at 0. The function
    returns the created (fig, ax) so callers can further customize or save
    the figure.

    Args:
        behavior_frame_metadata_path (Path): Path to CSV file containing at
            least the columns `x_pos_mm_interp`, `y_pos_mm_interp` and
            `received_time_us` used to plot the trajectory and color by time.
        output_path (Path | None): Optional path to save the figure.

    Returns:
        tuple[Figure, Axes]: The matplotlib Figure and Axes containing the plot.
    """
    behavior_frame_metadata_df = pd.read_csv(behavior_frame_metadata_path)

    fig, ax = plt.subplots(figsize=(7, 5))
    ax.set_title("Stage position trajectory")
    ax.set_xlabel("X Position (mm)")
    ax.set_ylabel("Y Position (mm)")
    ax.set_aspect("equal", adjustable="box")

    x_pos = behavior_frame_metadata_df["x_pos_mm_interp"].values
    y_pos = behavior_frame_metadata_df["y_pos_mm_interp"].values

    points = np.array([x_pos, y_pos]).T.reshape(-1, 1, 2)
    segments = np.concatenate([points[:-1], points[1:]], axis=1)

    colormap_name = "gnuplot"
    cmap = colormaps[colormap_name]

    times = behavior_frame_metadata_df["received_time_us"].values / 1e6  # us->s
    times = times - times[0]  # normalize to start at 0
    norm = Normalize(vmin=times.min(), vmax=times.max())
    lc = LineCollection(segments, cmap=cmap, norm=norm)

    lc.set_array(times[:-1])
    lc.set_linewidth(2)
    line = ax.add_collection(lc)

    cbar = fig.colorbar(line, ax=ax)
    cbar.set_label("Time (s)")
    ax.grid(True, linestyle="--", alpha=0.7)

    margin_x = 0.05 * (x_pos.max() - x_pos.min())
    margin_y = 0.05 * (y_pos.max() - y_pos.min())
    margin = max(margin_x, margin_y)
    ax.set_xlim(x_pos.min() - margin, x_pos.max() + margin)
    ax.set_ylim(y_pos.min() - margin, y_pos.max() + margin)

    if output_path is not None:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path, dpi=300)

    return fig, ax


def generate_summary_video(
    behavior_video_path: Path,
    output_path: Path,
    with_muscle: bool,
    draw_2dpose: bool = True,
    calcium_images_dir: Path | None = None,
    muscle_metadata_path: Path | None = None,
    experiment_parameters_path: Path | None = None,
    pose_2d_path: Path | None = None,
    muscle_vrange: tuple[int, int] | None = None,
    muscle_vrange_quantiles: tuple[float, float] | None = (97.0, 99.995),
    muscle_vrange_quantiles_sample_rate: float = 0.05,
    play_fps: int = 33,
    avg_chunks_per_worker: int = 10,
    crf: int = 17,
    preset: str = "slow",
    max_num_frames: int | None = None,
) -> None:
    """Generate a summary video combining behavior frames, predicted pose overlaid on
    behavior frames, and muscle images.

    Args:
        behavior_video_path (Path): Path to the aligned behavior video file.
        output_path (Path): Path where the summary video will be saved.
        with_muscle (bool): Whether to include muscle image panels in the output. If
            True, `calcium_images_dir` and `experiment_parameters_path` must be
            provided.
        draw_2dpose (bool): Whether to draw 2D pose on the behavior frames. If
            `align_fly` was False during upstream processing, this must be False. If
            True, `pose_2d_path` must be provided. Default: True.
        calcium_images_dir (Path | None): Directory containing processed calcium images.
        experiment_parameters_path (Path | None): Path to the experiment parameters
            metadata generated by the Spotlight recording software.
        pose_2d_path (Path | None): Path to 2D pose estimation results (HDF5 format).
        muscle_vrange (tuple[int, int] | None): Optional (vmin, vmax) for muscle
            image normalization. If None, computed adaptively.
        muscle_vrange_quantiles (tuple[float, float] | None): Percentiles for adaptive
            muscle range computation. For each sampled muscle image, these quantiles
            will be computed.
        muscle_vrange_quantiles_sample_rate (float): Fraction of muscle images to sample
            for range computation if muscle_vrange is None.
        play_fps (int): Frame rate for the output summary video. This is for
            visualization only and has no impact on the actual data (see
            `scripts.postprocess_recording.postprocess_recording_data`).
        avg_chunks_per_worker (int): Average number of frame chunks per parallel worker.
            Too small a value may lead to inefficient video read (many seeks). Too large
            a value may lead to imbalanced workload across workers.
        crf (int): Constant Rate Factor for video encoding quality. Lower is better.
            17-23 are reasonable values for visualization.
        preset (str): ffmpeg preset for encoding speed vs compression. Slower = more
            space-efficient compression.
        max_num_frames (int | None): Optional limit on number of frames to process
            (for testing). If None, process all frames.
    """
    logger = logging.getLogger(__name__)

    # Get behavior-muscle sync ratio
    sync_ratio = None
    if with_muscle:
        sync_ratio = get_behavior_muscle_sync_ratio(
            experiment_parameters_path=experiment_parameters_path
        )
        logger.info(f"Behavior to muscle frame sync ratio: {sync_ratio}.")

    # Index files to be used
    behavior_width, behavior_height, behavior_num_frames = get_video_info(
        behavior_video_path
    )
    if max_num_frames is not None:
        behavior_num_frames = min(behavior_num_frames, max_num_frames)
    muscle_id_to_path = None
    muscle_corr_behavior_ids = None
    muscle_frame_ids = None
    if with_muscle:
        muscle_id_to_path = find_files_per_frame_by_suffix(calcium_images_dir, ".tif")
        # Behavior->muscle mapping comes from the muscle metadata's drop-aware
        # corresponding_behavior_frame_id (see muscle.py), not from behavior // sync_ratio,
        # so it stays correct across any mid-recording dropped muscle frame.
        if muscle_metadata_path is None:
            raise ValueError(
                "muscle_metadata_path is required when with_muscle=True."
            )
        muscle_metadata_df = pd.read_csv(muscle_metadata_path).sort_values(
            "corresponding_behavior_frame_id"
        )
        muscle_corr_behavior_ids = muscle_metadata_df[
            "corresponding_behavior_frame_id"
        ].to_numpy()
        muscle_frame_ids = muscle_metadata_df["muscle_frame_id"].to_numpy()

    # Check if nominal width of image is incorrect
    if with_muscle:
        _muscle_img_sample = cv2.imread(
            str(list(muscle_id_to_path.values())[0]), cv2.IMREAD_UNCHANGED
        )
        assert len(_muscle_img_sample.shape) == 2, "Muscle image is not single channel"
        muscle_width = _muscle_img_sample.shape[1]
        if muscle_width != behavior_width:
            logger.warning(
                f"Behavior images have a width of {behavior_width} pixels, but "
                f"muscle images have a width of {muscle_width} pixels. This is likely "
                f"because the user set the desired ROI height is not allowed by the "
                f"camera, so the camera rounded it to the nearest allowed value. (Note: "
                f"the canonically oriented behavior images is 90-degree rotated and "
                f"flipped compared to how the camera sensor acquires them; hence it's "
                f"the ROI height parameter that matters. Taking the lower of the widths."
            )
            behavior_width = min(behavior_width, muscle_width)

    # If necessary, determine vmin and vmax of muscle images for visualization
    if with_muscle and muscle_vrange is None:
        calcium_image_paths = sorted(list(calcium_images_dir.glob("*.tif")))
        muscle_vrange = _determine_adaptive_muscle_vrange(
            muscle_vrange_quantiles,
            muscle_vrange_quantiles_sample_rate,
            calcium_image_paths,
        )
        logger.info(f"Determined adaptive muscle value range: {muscle_vrange}.")

    # Load 2D pose estimation data
    if draw_2dpose:
        with h5py.File(pose_2d_path, "r") as f:
            # pose_2d_data: (num_frames, num_keypoints, 2)
            pose_2d_data = f["keypoints_xy_post_alignment"][:]

    # Generate summary video frames
    with TemporaryDirectory() as tmpdir:
        tmpdir = Path(tmpdir)
        logger.info(f"Generating summary video frames in temporary directory {tmpdir}")

        # Use higher verbosity because total number of jobs is much lower than usual
        parallel_mapper = Parallel(
            n_jobs=-1, backend="loky", verbose=8 if logger.level <= logging.INFO else 0
        )
        effective_n_workers = parallel_mapper._effective_n_jobs()
        n_chunks = avg_chunks_per_worker * effective_n_workers
        chunk_size = (behavior_num_frames + n_chunks - 1) // n_chunks

        # Generate list of kwargs for parallel processing
        input_kwargs = []
        for chunk_start in range(0, behavior_num_frames, chunk_size):
            chunk_end = min(chunk_start + chunk_size, behavior_num_frames)
            chunk_behavior_frameids = list(range(chunk_start, chunk_end))
            if draw_2dpose:
                pose2d_data = pose_2d_data[chunk_behavior_frameids, :, :]
            else:
                pose2d_data = None
            input_kwargs.append(
                {
                    "behavior_video_path": behavior_video_path,
                    "behavior_frameids": chunk_behavior_frameids,
                    "behavior_shape": (behavior_height, behavior_width),
                    "output_dir": tmpdir,
                    "with_muscle": with_muscle,
                    "draw_2dpose": draw_2dpose,
                    # drop-aware behavior->muscle anchors (None if not with_muscle)
                    "muscle_corr_behavior_ids": muscle_corr_behavior_ids,
                    "muscle_frame_ids": muscle_frame_ids,
                    "muscle_id_to_path": muscle_id_to_path,  # already None if n/a
                    "muscle_vrange": muscle_vrange,  # already None if n/a
                    "pose_2d_data": pose2d_data,  # already None if not draw_2dpose
                }
            )

        # Run parallel processing
        logger.info(
            f"Generating summary video frames using {effective_n_workers} workers, "
            f"in {n_chunks} chunks of ~{chunk_size} frames each"
        )
        parallel_mapper(
            delayed(_draw_summary_video_frames)(**kwargs) for kwargs in input_kwargs
        )

        # Write video
        logger.info(f"Writing summary video to {output_path} at {play_fps} FPS")
        video_writer = get_video_writer(
            output_path,
            play_fps,
            crf=crf,
            preset=preset,
            logging=logger.level <= logging.INFO,
        )
        frame_paths = sorted(
            list(tmpdir.glob("summary_video_frame_*.jpg")),
            key=lambda path: int(path.stem.split("_")[-1]),
        )
        for path in frame_paths:
            frame = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
            video_writer.write(frame)
        video_writer.close()


def _draw_summary_video_frames(
    behavior_video_path: Path,
    behavior_frameids: list[int],
    behavior_shape: tuple[int, int],
    output_dir: Path,
    with_muscle: bool,
    draw_2dpose: bool = True,
    muscle_corr_behavior_ids: np.ndarray | None = None,
    muscle_frame_ids: np.ndarray | None = None,
    muscle_id_to_path: dict[int, Path] | None = None,
    muscle_vrange: tuple[int, int] | None = None,
    pose_2d_data: np.ndarray | None = None,
):
    logger = logging.getLogger(__name__)

    # Initialize canvas
    num_panels = 1
    if draw_2dpose:
        num_panels += 1
    if with_muscle:
        num_panels += 1
    panel_width = behavior_shape[1]
    canvas_width = panel_width * num_panels
    canvas_height = behavior_shape[0]
    canvas = np.zeros((canvas_height, canvas_width, 3), dtype=np.uint8)

    # Initialize behavior video reader
    video_reader = cv2.VideoCapture(str(behavior_video_path))
    if not video_reader.isOpened():
        logger.error(f"Error: Could not open behavior video {behavior_video_path}.")
        raise RuntimeError("Could not open behavior video.")
    assert all(
        behavior_frameids[i] + 1 == behavior_frameids[i + 1]
        for i in range(len(behavior_frameids) - 1)
    ), "behavior_frameids must be consecutive for efficient video reading."
    video_reader.set(cv2.CAP_PROP_POS_FRAMES, behavior_frameids[0])

    # Buffer for current muscle image (not updated every behavior frame)
    _current_muscle_frameid = None
    _current_muscle_image = None

    # Generate frames
    for i, behavior_frameid in enumerate(behavior_frameids):
        ret, behavior_image = video_reader.read()
        if not ret:
            logger.error(
                f"Failed to read frame {behavior_frameid} from behavior video."
            )
            raise RuntimeError("Failed to read behavior frame.")
        behavior_image = behavior_image[:, :, 0]

        # Plot behavior frame
        canvas[:, :panel_width, :] = behavior_image[:, :, None]
        curr_col_start = panel_width

        # Plot behavior frame with pose overlay
        if draw_2dpose:
            behavior_with_pose = np.repeat(behavior_image[:, :, None], 3, axis=2)
            draw_2dpose_on_single_frame(behavior_with_pose, pose_2d_data[i, :, :])
            col_slice = slice(curr_col_start, curr_col_start + panel_width)
            canvas[:, col_slice, :] = behavior_with_pose
            curr_col_start += panel_width

        # Plot muscle image (if requested)
        if with_muscle:
            assert muscle_corr_behavior_ids is not None
            assert muscle_vrange is not None
            # Nearest muscle frame by the drop-aware corresponding_behavior_frame_id
            # anchors (see muscle.py), so a mid-recording dropped muscle frame does not
            # offset the overlay for the rest of the recording.
            muscle_frameid = _nearest_muscle_frameid(
                behavior_frameid, muscle_corr_behavior_ids, muscle_frame_ids
            )
            if muscle_frameid != _current_muscle_frameid:
                _current_muscle_frameid = muscle_frameid
                if muscle_frameid not in muscle_id_to_path:
                    logger.warning(
                        f"Muscle frame ID {muscle_frameid} not found. Skipping."
                    )
                    _current_muscle_image = np.zeros(behavior_shape, dtype=np.uint8)
                else:
                    muscle_image_path = muscle_id_to_path[muscle_frameid]
                    muscle_image = cv2.imread(
                        str(muscle_image_path), cv2.IMREAD_UNCHANGED
                    )
                    muscle_image_norm = (
                        muscle_image.astype(np.float32) - muscle_vrange[0]
                    ) / (muscle_vrange[1] - muscle_vrange[0])
                    muscle_image_norm = np.clip(muscle_image_norm, 0, 1)
                    _current_muscle_image = (muscle_image_norm * 255.0).astype(np.uint8)
            col_slice = slice(curr_col_start, curr_col_start + panel_width)
            canvas[:, col_slice, 1] = _current_muscle_image  # green channel

        # Write frame to disk
        output_path = output_dir / f"summary_video_frame_{behavior_frameid:06d}.jpg"
        cv2.imwrite(str(output_path), canvas)

    video_reader.release()


def draw_2dpose_on_single_frame(
    image,
    nodes_xy,
    keypoint_colors=[(31, 119, 180), (255, 127, 14), (44, 160, 44)],
    keypoint_radius=10,
    line_color=(128, 128, 128),
    line_width=4,
):
    """
    Draws a fly skeleton with 3 keypoints (neck, thorax, abdomen) on the given image.

    Args:
        image (np.ndarray): The image on which to draw the skeleton.
        nodes_xy (np.ndarray): An array of shape (3, 2) containing the (x, y)
            coordinates of the 3 keypoints.
        keypoint_colors (list of tuple, optional): List of RGB colors for each keypoint.
        keypoint_radius (int, optional): Radius of the circles representing keypoints.
        line_color (tuple, optional): RGB color for the lines connecting keypoints.
        line_width (int, optional): Width of the lines connecting keypoints.

    Returns:
        None: The function modifies the input image in place.
    """
    for j in range(1, nodes_xy.shape[0]):
        prev_pt_xy = nodes_xy[j - 1, :]
        curr_pt_xy = nodes_xy[j, :]
        if np.any(np.isnan(prev_pt_xy)) or np.any(np.isnan(curr_pt_xy)):
            continue  # Skip if any coordinate is NaN
        cv2.line(
            image,
            (int(round(prev_pt_xy[0])), int(round(prev_pt_xy[1]))),
            (int(round(curr_pt_xy[0])), int(round(curr_pt_xy[1]))),
            line_color[::-1],  # Convert RGB to BGR
            line_width,
        )
    for j in range(nodes_xy.shape[0]):
        curr_pt_xy = nodes_xy[j, :]
        if np.any(np.isnan(curr_pt_xy)):
            continue  # Skip if any coordinate is NaN
        cv2.circle(
            image,
            (int(round(curr_pt_xy[0])), int(round(curr_pt_xy[1]))),
            keypoint_radius,
            keypoint_colors[j][::-1],  # Convert RGB to BGR
            -1,
        )


def _determine_adaptive_muscle_vrange(
    muscle_vrange_quantiles,
    muscle_vrange_quantiles_sample_rate,
    muscle_image_paths,
    vmin_percentile_of_quantiles=50.0,
    vmax_percentile_of_quantiles=95.0,
):
    """Determine an adaptive (vmin, vmax) for muscle image visualization.

    The function samples a subset of the provided muscle images, computes the
    requested quantiles for each sampled image, then computes robust percentiles
    across those per-image quantiles to produce final vmin and vmax values.
    Pixels with value 0 are ignored when computing quantiles.

    Args:
        muscle_vrange_quantiles (tuple[float, float]): Percentiles to compute on
            each sampled image (e.g. (97.0, 99.995)). Must not be None.
        muscle_vrange_quantiles_sample_rate (float): Fraction of images to
            sample when determining the range (0 < sample_rate <= 1).
        muscle_image_paths (Sequence[Path]): List of file paths to muscle images
            (tif files) to sample from.
        vmin_percentile_of_quantiles (float): Percentile to take across the
            per-image lower-quantiles to produce the final vmin (default 50.0).
        vmax_percentile_of_quantiles (float): Percentile to take across the
            per-image upper-quantiles to produce the final vmax (default 95.0).

    Returns:
        tuple[int, int]: (vmin, vmax) integer values suitable for clipping and
        mapping muscle images to display range.

    Raises:
        ValueError: If ``muscle_vrange_quantiles`` is None or if the sample rate
            is invalid.
    """
    logger = logging.getLogger(__name__)

    if muscle_vrange_quantiles is None:
        logger.error(
            "User must specify either muscle_vrange or muscle_vrange_quantiles."
        )
        raise ValueError("Unspecified muscle_vrange or muscle_vrange_quantiles.")

    if not (0 < muscle_vrange_quantiles_sample_rate <= 1.0):
        raise ValueError("muscle_vrange_quantiles_sample_rate must be in (0, 1].")

    sample_every_k = max(1, int(1 / muscle_vrange_quantiles_sample_rate))
    paths_to_check = muscle_image_paths[::sample_every_k]

    quantiles = np.full((len(paths_to_check), 2), np.nan)
    logger.info("Detecting muscle vrange adaptively...")
    for i, path in enumerate(paths_to_check):
        image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        if (image == 0).all():
            logger.warning(f"Muscle image {path} is all zeros, skipping.")
            continue
        quantiles[i, :] = np.percentile(image[image != 0], muscle_vrange_quantiles)

    if np.isnan(quantiles).all():
        logger.error("All sampled muscle images are empty (all zeros).")
        raise RuntimeError("Cannot determine muscle vrange from empty images.")

    vmin = np.nanpercentile(quantiles[:, 0], vmin_percentile_of_quantiles)
    vmax = np.nanpercentile(quantiles[:, 1], vmax_percentile_of_quantiles)

    return int(vmin), int(vmax)


def generate_overlay_samples(
    behavior_video_path: Path,
    calcium_images_dir: Path,
    muscle_metadata_path: Path,
    experiment_parameters_path: Path,
    output_dir: Path,
    muscle_vrange: tuple[int, int] | None = None,
    muscle_vrange_quantiles: tuple[float, float] | None = (97.0, 99.995),
    muscle_vrange_quantiles_sample_rate: float = 0.05,
    num_samples: int = 100,
) -> None:
    """Generate sample overlay images combining behavior and muscle frames. This is
    useful for sanity-checking the alignment between behavior and muscle data.
    Arguments are similar to generate_summary_video."""
    logger = logging.getLogger(__name__)

    # Load muscle frames metadata
    muscle_metadata_df = pd.read_csv(muscle_metadata_path)
    sample_interval = len(muscle_metadata_df) // num_samples
    sample_muscle_frameids = np.arange(0, len(muscle_metadata_df), sample_interval)
    sample_muscle_frameids = np.unique(sample_muscle_frameids)
    num_samples = len(sample_muscle_frameids)

    # If necessary, determine vmin and vmax of muscle images for visualization
    if muscle_vrange is None:
        calcium_image_paths = sorted(list(calcium_images_dir.glob("*.tif")))
        muscle_vrange = _determine_adaptive_muscle_vrange(
            muscle_vrange_quantiles,
            muscle_vrange_quantiles_sample_rate,
            calcium_image_paths,
        )
        print(f"Determined adaptive muscle value range: {muscle_vrange}.")

    # Get behavior-muscle sync ratio
    sync_ratio = get_behavior_muscle_sync_ratio(
        experiment_parameters_path=experiment_parameters_path
    )
    logger.info(f"Behavior to muscle frame sync ratio: {sync_ratio}.")

    # Open behavior video
    behavior_video_reader = cv2.VideoCapture(str(behavior_video_path))

    # Generate samples
    print(f"Generating {num_samples} samples overlay images...")
    output_dir.mkdir(parents=True, exist_ok=True)
    for muscle_frameid in sample_muscle_frameids:
        metadata_entry = muscle_metadata_df.iloc[muscle_frameid]
        assert metadata_entry["muscle_frame_id"] == muscle_frameid
        behavior_frameid = int(metadata_entry["corresponding_behavior_frame_id"])
        muscle_path = calcium_images_dir / f"muscle_frame_{muscle_frameid:09d}.tif"
        muscle_image = cv2.imread(str(muscle_path), cv2.IMREAD_UNCHANGED)
        # The muscle camera captures first frame only in the second cycle due to its
        # rolling shutter
        behavior_video_reader.set(cv2.CAP_PROP_POS_FRAMES, behavior_frameid)
        ret, behavior_image = behavior_video_reader.read()
        if not ret:
            logger.warning(
                f"Could not read behavior frame {behavior_frameid} for muscle "
                f"frame {muscle_frameid}. Skipping."
            )
            continue
        behavior_image = behavior_image[:, :, 0]

        # Overlay images
        assert behavior_image.shape == muscle_image.shape
        overlay = np.zeros((*behavior_image.shape, 3), dtype=np.uint8)
        overlay[:, :, 2] = behavior_image  # red (opencv uses BGR order)
        overlay[:, :, 1] = _to_uint8(muscle_image, muscle_vrange)  # green

        # Save overlay image
        overlay_path = output_dir / f"behavior_frame_{behavior_frameid:06d}.jpg"
        cv2.imwrite(str(overlay_path), overlay)

    behavior_video_reader.release()


def generate_calcium_fiducial_overlay_samples(
    calcium_images_dir: Path,
    fiducial_images_dir: Path,
    muscle_metadata_path: Path,
    output_dir: Path,
    num_samples: int = 100,
    vrange_quantiles: tuple[float, float] = (2.0, 99.7),
) -> None:
    """Generate sample overlays of the warped calcium (green) and fiducial (magenta)
    frames, for sanity-checking the fiducial-to-calcium homography. Files are named
    by behavior frame ID, like the muscle-behavior overlays from
    generate_overlay_samples.

    Each camera is displayed with one fixed (vmin, vmax), determined from the sampled
    frames as in generate_summary_video (see `_determine_adaptive_muscle_vrange`,
    with `vrange_quantiles` as the per-frame quantiles), so that brightness is
    comparable across samples.
    """
    logger = logging.getLogger(__name__)

    muscle_metadata_df = pd.read_csv(muscle_metadata_path)
    sample_interval = max(len(muscle_metadata_df) // num_samples, 1)
    sample_muscle_frameids = np.arange(0, len(muscle_metadata_df), sample_interval)
    filenames = [f"muscle_frame_{i:09d}.tif" for i in sample_muscle_frameids]

    calcium_vrange = _determine_adaptive_muscle_vrange(
        vrange_quantiles, 1.0, [calcium_images_dir / name for name in filenames]
    )
    fiducial_vrange = _determine_adaptive_muscle_vrange(
        vrange_quantiles, 1.0, [fiducial_images_dir / name for name in filenames]
    )

    logger.info(
        f"Generating {len(sample_muscle_frameids)} calcium-fiducial overlay images..."
    )
    output_dir.mkdir(parents=True, exist_ok=True)
    for muscle_frameid, filename in zip(sample_muscle_frameids, filenames):
        metadata_entry = muscle_metadata_df.iloc[muscle_frameid]
        if metadata_entry["muscle_frame_id"] != muscle_frameid:
            raise ValueError(
                f"Row {muscle_frameid} of {muscle_metadata_path} has muscle frame ID "
                f"{metadata_entry['muscle_frame_id']}; expected one row per muscle "
                "frame, in order."
            )
        behavior_frameid = int(metadata_entry["corresponding_behavior_frame_id"])
        calcium = cv2.imread(str(calcium_images_dir / filename), cv2.IMREAD_UNCHANGED)
        fiducial = cv2.imread(str(fiducial_images_dir / filename), cv2.IMREAD_UNCHANGED)
        calcium = _to_uint8(calcium, calcium_vrange)
        fiducial = _to_uint8(fiducial, fiducial_vrange)
        overlay = np.dstack([fiducial, calcium, fiducial])  # BGR
        overlay_path = output_dir / f"behavior_frame_{behavior_frameid:06d}.jpg"
        cv2.imwrite(str(overlay_path), overlay)


def _to_uint8(image: np.ndarray, vrange: tuple[int, int]) -> np.ndarray:
    """Map [vmin, vmax] of `image` to [0, 255], clipping values outside it."""
    normalized = (image.astype(np.float32) - vrange[0]) / (vrange[1] - vrange[0])
    return (255 * np.clip(normalized, 0, 1)).astype(np.uint8)
