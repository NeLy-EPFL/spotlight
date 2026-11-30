import re

import numpy as np
import yaml
import cv2
import tyro
from dataclasses import dataclass
from datetime import datetime
from typing import Annotated, Callable, NamedTuple
from pathlib import Path
from tqdm import tqdm
import matplotlib.pyplot as plt
from joblib import Parallel, delayed

from spotlight_tools.calibration.charuco import get_gizem_board


def load_muscle_frame(
    path: str, low_pct: float = 10, high_pct: float = 95
) -> np.ndarray:
    """Read 16-bit TIF muscle image and normalize to 0-255 using percentile clipping."""
    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    q_low = np.percentile(image, low_pct)
    q_high = np.percentile(image, high_pct)
    image = (image - q_low) / (q_high - q_low)
    image = np.clip(image, 0, 1)
    return (image * 255).astype(np.uint8)


def load_behavior_frame(path: str) -> np.ndarray:
    """Read 8-bit JPG behavior image."""
    return cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)


def preprocess_image(image: np.ndarray) -> np.ndarray:
    """Apply bilateral filtering and CLAHE to enhance image quality."""
    img = cv2.bilateralFilter(image, d=5, sigmaColor=50, sigmaSpace=50)
    img = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(img)
    return img


def visualize_charuco_detection(
    image: np.ndarray,
    charuco_corners: np.ndarray,
    charuco_ids: np.ndarray,
    marker_corners: np.ndarray,
    marker_ids: np.ndarray,
    camera: str,
) -> plt.Figure:
    """Visualize ChArUco detection results."""
    fig, ax = plt.subplots(figsize=(10, 8))

    # Create a copy for drawing (cv2 functions modify in-place)
    display_image = image.copy()

    # Draw ArUco markers
    if marker_ids is not None and len(marker_ids) > 0:
        # Convert to 3-channel for colored drawings
        if len(display_image.shape) == 2:
            display_image = cv2.cvtColor(display_image, cv2.COLOR_GRAY2RGB)
        cv2.aruco.drawDetectedMarkers(display_image, marker_corners, marker_ids)

    # Display image
    if len(display_image.shape) == 2:
        ax.imshow(display_image, cmap="gray")
    else:
        ax.imshow(display_image)

    # Draw ChArUco corners
    if charuco_ids is not None and len(charuco_ids) > 0:
        for i, (corner, corner_id) in enumerate(zip(charuco_corners, charuco_ids)):
            x, y = corner.ravel()
            ax.plot(x, y, "ro", markersize=2)
            ax.text(x, y, str(corner_id[0]), color="yellow", fontsize=6)

    ax.set_title(
        f"{camera}: Detected {len(charuco_ids) if charuco_ids is not None else 0} ChArUco corners"
    )
    ax.axis("off")

    return fig


def visualize_exclusion_zone(
    matching_data: dict,
    output_path: Path,
    noise_threshold_px: float = 1.0,
) -> None:
    """
    Visualize corner detection offsets from median image detection in a grid layout.
    Each subplot shows one corner ID with detections plotted as offsets from median.
    One figure is saved per camera.

    Args:
        matching_data: Dictionary with matching corners data including raw detections
        output_path: Path to save the visualization
        noise_threshold_px: Exclusion radius in pixels
    """
    # Get all stage positions and assign colors
    stage_positions = sorted(matching_data.keys())
    n_stages = len(stage_positions)
    if n_stages < 20:
        stage_colors = plt.cm.tab20(np.linspace(0, 1, n_stages))
    else:
        # use jet but make sure uses the whole range of colors
        stage_colors = plt.cm.jet(np.linspace(0, 1, n_stages))

    stage_to_color = {stage: stage_colors[i] for i, stage in enumerate(stage_positions)}

    for camera in matching_data[stage_positions[0]]["cameras"]:
        # Collect all corner IDs and their detections across all stage positions
        all_corners_data = {}  # corner_id -> list of (detection, median_corner_from_median_image, stage_key)

        for stage_key, data in matching_data.items():
            cam_data = data["cameras"][camera]
            corners_by_id = cam_data.corners_by_id
            median_corners = cam_data.median_corners
            median_ids = cam_data.median_ids.flatten()

            # Process each corner ID
            for idx, corner_id in enumerate(median_ids):
                detections = corners_by_id.get(corner_id, [])
                if len(detections) == 0:
                    continue

                # Get median corner position from median image
                median_corner = median_corners[idx].ravel()

                # Store detections with their median reference and stage position
                if corner_id not in all_corners_data:
                    all_corners_data[corner_id] = []

                for det in detections:
                    all_corners_data[corner_id].append((det, median_corner, stage_key))

        # Skip if no data
        if len(all_corners_data) == 0:
            print(
                f"No corner detections found for {camera} camera. Skipping exclusion zone visualization."
            )
            continue

        # Create grid layout
        unique_corner_ids = sorted(all_corners_data.keys())
        n_corners = len(unique_corner_ids)

        # Determine grid size
        n_cols = min(8, n_corners)
        n_rows = int(np.ceil(n_corners / n_cols))

        fig, axes = plt.subplots(n_rows, n_cols, figsize=(n_cols * 2.5, n_rows * 2.5))
        if n_rows == 1 and n_cols == 1:
            axes = np.array([[axes]])
        elif n_rows == 1:
            axes = axes.reshape(1, -1)
        elif n_cols == 1:
            axes = axes.reshape(-1, 1)

        # Plot each corner
        for plot_idx, corner_id in enumerate(unique_corner_ids):
            row = plot_idx // n_cols
            col = plot_idx % n_cols
            ax = axes[row, col]

            # Compute offsets from median image detection
            detections_and_medians = all_corners_data[corner_id]
            offsets_x = []
            offsets_y = []
            distances = []
            colors = []

            for det, median_corner, stage_key in detections_and_medians:
                offset = det - median_corner
                offsets_x.append(offset[0])
                offsets_y.append(offset[1])
                distances.append(np.linalg.norm(offset))
                colors.append(stage_to_color[stage_key])

            offsets_x = np.array(offsets_x)
            offsets_y = np.array(offsets_y)
            distances = np.array(distances)
            colors = np.array(colors)

            # Plot all detections with colors representing stage positions
            ax.scatter(
                offsets_x,
                offsets_y,
                c=colors,
                s=1,
                alpha=0.7,
                edgecolors="black",
                linewidths=0.5,
            )

            # Draw origin (median position)
            ax.scatter(0, 0, c="blue", s=25, marker="+", zorder=5, label="Median")

            # Draw exclusion circle
            circle = plt.Circle(
                (0, 0),
                noise_threshold_px,
                color="blue",
                fill=False,
                linestyle="--",
                alpha=0.5,
                linewidth=1.5,
            )
            ax.add_artist(circle)

            # Axis lines
            ax.axhline(0, color="gray", linestyle="-", alpha=0.3, linewidth=0.5)
            ax.axvline(0, color="gray", linestyle="-", alpha=0.3, linewidth=0.5)

            # Set limits
            max_offset = max(
                noise_threshold_px * 2,
                (
                    np.max(np.abs(offsets_x))
                    if len(offsets_x) > 0
                    else noise_threshold_px * 2
                ),
                (
                    np.max(np.abs(offsets_y))
                    if len(offsets_y) > 0
                    else noise_threshold_px * 2
                ),
            )
            ax.set_xlim(-max_offset, max_offset)
            ax.set_ylim(-max_offset, max_offset)

            ax.set_xlabel("X offset (px)", fontsize=8)
            ax.set_ylabel("Y offset (px)", fontsize=8)
            ax.set_title(
                f"ID {corner_id} (n={len(detections_and_medians)})", fontsize=9
            )
            ax.grid(True, alpha=0.2, linewidth=0.5)
            ax.set_aspect("equal")
            ax.tick_params(labelsize=7)

        # Hide unused subplots except the last two (reserved for legend)
        for plot_idx in range(n_corners, n_rows * n_cols - 2):
            row = plot_idx // n_cols
            col = plot_idx % n_cols
            axes[row, col].axis("off")

        # Create a legend for stage positions using the last two subplots
        # Use the last two unused subplots for legend
        if n_corners < n_rows * n_cols - 1:
            # Get the last two axes for legend
            legend_ax1 = axes.flatten()[-2]
            legend_ax2 = axes.flatten()[-1]
            legend_ax1.axis("off")
            legend_ax2.axis("off")

            # Create legend handles for stage positions
            from matplotlib.patches import Patch

            legend_elements = [
                Patch(
                    facecolor=stage_to_color[stage],
                    edgecolor="black",
                    label=stage,
                )
                for stage in stage_positions
            ]

            # Split legend into two axes with 5 columns each
            mid_point = len(legend_elements) // 2
            legend_ax1.legend(
                handles=legend_elements[:mid_point],
                loc="center",
                fontsize=7,
                ncol=5,
                title="Stage Positions",
                title_fontsize=8,
            )
            legend_ax2.legend(
                handles=legend_elements[mid_point:], loc="center", fontsize=7, ncol=5
            )

        # Add overall title
        fig.suptitle(
            f"{camera.capitalize()} Camera: Corner Offsets from Median Image Detection\n"
            f"({noise_threshold_px}px exclusion radius)",
            fontsize=14,
            fontweight="bold",
        )

        plt.tight_layout(rect=[0, 0, 1, 0.97])

        # Save with camera-specific filename
        output_path_camera = (
            output_path.parent / f"{output_path.stem}_{camera}{output_path.suffix}"
        )
        fig.savefig(output_path_camera, dpi=300, bbox_inches="tight")
        plt.close(fig)

        print(
            f"{camera.capitalize()} camera exclusion zone visualization saved to {output_path_camera}"
        )


class CameraSpec(NamedTuple):
    """How run-charuco-homography-scan saves a camera's frames, and how to read
    them."""

    folder: str  # subfolder of the scan directory
    extension: str
    detector: str  # ChArUco detector parameter set (see `detect_corners`)
    load_frame: Callable[[Path], np.ndarray]  # reads a frame as 8-bit grayscale


# Cameras captured by run-charuco-homography-scan. The two muscle cameras
# (calcium and fiducial) share the muscle camera detector parameters.
CAMERAS = {
    "behavior": CameraSpec(
        "behavior_camera", ".jpg", "behavior_camera", load_behavior_frame
    ),
    "calcium": CameraSpec("calcium_camera", ".tif", "muscle_camera", load_muscle_frame),
    "fiducial": CameraSpec(
        "fiducial_camera", ".tif", "muscle_camera", load_muscle_frame
    ),
}


class HomographyPair(NamedTuple):
    """A homography to fit, from the `src` camera to the `dst` camera, saved under
    `forward_key` (and its inverse under `inverse_key`) in the result YAML."""

    src: str
    dst: str
    forward_key: str
    inverse_key: str


HOMOGRAPHY_PAIRS = [
    HomographyPair("behavior", "calcium", "behavior_to_calcium", "calcium_to_behavior"),
    HomographyPair("fiducial", "calcium", "fiducial_to_calcium", "calcium_to_fiducial"),
]


# Scan file name stem: homography_scan_pos{index:03d}_frame{i}
SCAN_FILE_STEM = re.compile(r"homography_scan_(?P<position>pos\d+)_frame\d+")
# Scan file name stem before position indices: homography_scan_x{x}_y{y}_frame{i}
LEGACY_SCAN_FILE_STEM = re.compile(
    r"homography_scan_(?P<position>x-?[\d.]+_y-?[\d.]+)_frame\d+"
)


def group_images_by_position(image_dir: Path, extension: str) -> dict:
    """
    Group image paths by stage position, collecting all frames at each position.

    Args:
        image_dir: Directory containing images
        extension: File extension (e.g., '.jpg', '.tif')

    Returns:
        Dictionary mapping a position label (e.g. "pos001") -> list of image paths
    """
    image_paths = sorted(image_dir.glob(f"*{extension}"))
    if len(image_paths) == 0:
        raise ValueError(f"No images with extension {extension} found in {image_dir}")

    matches = [SCAN_FILE_STEM.fullmatch(path.stem) for path in image_paths]
    if not all(matches):
        return _group_legacy_images_by_position(image_dir, image_paths)

    images_by_pos = {}
    for path, match in zip(image_paths, matches):
        images_by_pos.setdefault(match["position"], []).append(path)
    return images_by_pos


def _group_legacy_images_by_position(image_dir: Path, image_paths: list) -> dict:
    """`group_images_by_position` for scans whose file names carry the stage
    position instead of a position index. Positions are labelled "x{x}_y{y}"."""
    print(
        f"Warning: {image_dir} uses the old scan file names "
        "(homography_scan_x{x}_y{y}_frame{i}). Rerun run-charuco-homography-scan to "
        "get the current format (homography_scan_pos{index}_frame{i})."
    )
    images_by_pos = {}
    for path in image_paths:
        match = LEGACY_SCAN_FILE_STEM.fullmatch(path.stem)
        if match is None:
            raise ValueError(f"Unexpected scan file name: {path}")
        images_by_pos.setdefault(match["position"], []).append(path)
    return images_by_pos


@dataclass
class CameraDetection:
    """ChArUco detections of one camera at one stage position.

    All coordinates are in the saved images' pixel coordinates, even if the
    camera sees the board mirrored (see `detect_corners_robustly`).
    """

    # Denoised position of each corner, by corner ID: the median of the per-frame
    # detections close to the median-image detection. Used for fitting.
    positions: dict[int, np.ndarray]
    # Whether the board was detected on horizontally flipped frames
    mirrored: bool
    # Per-frame detections of each corner, by corner ID
    corners_by_id: dict[int, list[np.ndarray]]
    # Detection in the median image, as returned by `CharucoBoard.detect_corners`
    median_corners: np.ndarray
    median_ids: np.ndarray
    median_markers: tuple
    median_marker_ids: np.ndarray
    # Total number of per-frame detections, and the distances to the median-image
    # detection of the rejected ones
    total_detections: int
    rejected_distances: list[float]
    # Preprocessed median image, kept only until it is visualized
    median_image: np.ndarray | None


def _flip_x(points: np.ndarray, width: int) -> np.ndarray:
    """Map points (x in the last axis' first entry) to a horizontally flipped
    image of the given width, or back."""
    flipped = np.array(points, copy=True)
    flipped[..., 0] = width - 1 - flipped[..., 0]
    return flipped


def detect_corners_robustly(
    charuco_board,
    camera: str,
    paths: list,
    noise_threshold_px: float,
) -> CameraDetection | None:
    """
    Detect ChArUco corners in all frames of one camera at one stage position,
    rejecting per-frame detections that deviate from the median-image detection.

    A camera may see the board mirrored (e.g. through an extra mirror in the
    light path). Mirrored markers mostly fail to decode, and the few that do get
    wrong IDs, so detection runs on whichever orientation of the frames finds
    more corners. The results are then mapped back to the saved images'
    coordinates, so the caller never needs to know about the flip.

    Returns:
        The detections, or None if the median-image detection failed.
    """
    spec = CAMERAS[camera]
    frames = [spec.load_frame(path) for path in paths]

    # Detect corners in the preprocessed median frame, as saved and mirrored
    median_image = preprocess_image(np.median(frames, axis=0).astype(np.uint8))
    median_detection = charuco_board.detect_corners(
        median_image, camera=spec.detector, subpixel_refinement=True
    )
    mirrored_detection = charuco_board.detect_corners(
        cv2.flip(median_image, 1), camera=spec.detector, subpixel_refinement=True
    )

    def num_corners(detection):
        return 0 if detection[1] is None else len(detection[1])

    mirrored = num_corners(mirrored_detection) > num_corners(median_detection)
    if mirrored:
        frames = [cv2.flip(frame, 1) for frame in frames]
        median_detection = mirrored_detection
    median_corners, median_ids, median_markers, median_marker_ids = median_detection
    if median_ids is None or len(median_ids) == 0:
        return None
    median_ids_flat = median_ids.flatten()

    # Collect detections in all individual frames by corner ID
    corners_by_id = {corner_id: [] for corner_id in median_ids_flat}
    for frame in frames:
        corners, ids, _, _ = charuco_board.detect_corners(
            preprocess_image(frame), camera=spec.detector, subpixel_refinement=True
        )
        if ids is None:
            continue
        for corner, corner_id in zip(corners, ids):
            if corner_id[0] in corners_by_id:
                corners_by_id[corner_id[0]].append(corner.ravel())

    # Keep detections close to the median-image detection and take their median
    positions = {}
    rejected_distances = []
    total_detections = 0
    for idx, corner_id in enumerate(median_ids_flat):
        detections = corners_by_id[corner_id]
        total_detections += len(detections)
        median_corner = median_corners[idx].ravel()
        valid_detections = []
        for det in detections:
            dist = np.linalg.norm(det - median_corner)
            if dist <= noise_threshold_px:
                valid_detections.append(det)
            else:
                rejected_distances.append(dist)
        if len(valid_detections) > 0:
            positions[corner_id] = np.median(valid_detections, axis=0)

    if len(positions) == 0:
        return None

    # Map everything detected on flipped frames back to the saved images
    if mirrored:
        width = median_image.shape[1]
        positions = {i: _flip_x(pos, width) for i, pos in positions.items()}
        corners_by_id = {
            i: [_flip_x(det, width) for det in dets]
            for i, dets in corners_by_id.items()
        }
        median_corners = _flip_x(median_corners, width)
        median_markers = tuple(_flip_x(marker, width) for marker in median_markers)

    return CameraDetection(
        positions=positions,
        mirrored=mirrored,
        corners_by_id=corners_by_id,
        median_corners=median_corners,
        median_ids=median_ids,
        median_markers=median_markers,
        median_marker_ids=median_marker_ids,
        total_detections=total_detections,
        rejected_distances=rejected_distances,
        median_image=median_image,
    )


def process_stage_position(
    stage_key: str,
    paths_by_camera: dict,
    visualization_dir: Path | None = None,
    noise_threshold_px: float = 1.0,
) -> tuple:
    """
    Process all frames at a single stage position, rejecting noisy detections.

    Args:
        stage_key: Position label (see `group_images_by_position`)
        paths_by_camera: Camera name -> list of image paths at this position
        visualization_dir: Optional directory to save detection visualizations
        noise_threshold_px: Maximum allowed deviation from median detection (pixels)

    Returns:
        Tuple of (stage_key, matching_data_dict) or (None, None) if processing failed
    """
    # Create CharucoBoard inside worker process (can't be pickled)
    charuco_board = get_gizem_board()

    detections = {}
    for camera, paths in paths_by_camera.items():
        detection = detect_corners_robustly(
            charuco_board, camera, paths, noise_threshold_px
        )
        if detection is None:
            print(f"Warning: Detection failed in {camera} camera at {stage_key}")
            return None, None
        detections[camera] = detection

    # Match corners by ID for each homography whose cameras were captured
    matches = {}
    for pair in HOMOGRAPHY_PAIRS:
        src, dst = pair.src, pair.dst
        if src not in detections or dst not in detections:
            continue
        src_positions = detections[src].positions
        dst_positions = detections[dst].positions
        common_ids = sorted(set(src_positions) & set(dst_positions))
        if len(common_ids) < 4:
            print(
                f"Warning: Only {len(common_ids)} common {src}/{dst} corners found "
                f"for stage position {stage_key}"
            )
            continue
        matches[pair.forward_key] = [
            (src_positions[corner_id], dst_positions[corner_id])
            for corner_id in common_ids
        ]

    # Visualize median detections if requested
    if visualization_dir is not None:
        viz_name = f"{stage_key}.png"
        for camera, detection in detections.items():
            viz_dir = visualization_dir / CAMERAS[camera].folder
            viz_dir.mkdir(parents=True, exist_ok=True)
            fig = visualize_charuco_detection(
                detection.median_image,
                detection.median_corners,
                detection.median_ids,
                detection.median_markers,
                detection.median_marker_ids,
                camera,
            )
            fig.savefig(viz_dir / viz_name, dpi=300, bbox_inches="tight")
            plt.close(fig)

    # Drop the images, which are only needed for the visualization above
    for detection in detections.values():
        detection.median_image = None

    matching_data_dict = {
        "matches": matches,
        "num_frames": len(paths_by_camera["behavior"]),
        "cameras": detections,
    }

    return stage_key, matching_data_dict


def find_camera_dirs(calibration_image_dir: Path) -> dict[str, Path]:
    """
    Find the scan image directory of each camera. The fiducial camera is skipped
    (with a warning) if the scan predates it.

    Returns:
        Dictionary mapping camera name -> image directory
    """
    camera_dirs = {}
    for camera, spec in CAMERAS.items():
        camera_dir = calibration_image_dir / spec.folder
        if camera == "calcium" and not camera_dir.exists():
            camera_dir = _find_legacy_calcium_dir(calibration_image_dir)
        if camera_dir.exists():
            camera_dirs[camera] = camera_dir
        elif camera == "fiducial":
            print(
                f"Warning: {camera_dir} does not exist (scan predates the fiducial "
                "camera). Skipping the fiducial homography."
            )
        else:
            raise FileNotFoundError(
                f"Directory {camera_dir} does not exist. Run calibration scan first."
            )
    return camera_dirs


def _find_legacy_calcium_dir(calibration_image_dir: Path) -> Path:
    """Return the calcium camera's image directory in scans that predate the
    fiducial camera, where it is called "muscle_camera", if it exists (otherwise
    the current one)."""
    legacy_dir = calibration_image_dir / "muscle_camera"
    if not legacy_dir.exists():
        return calibration_image_dir / CAMERAS["calcium"].folder
    print(
        f"Warning: {calibration_image_dir} has the calcium camera images in the old "
        "muscle_camera/ folder (now calcium_camera/). Rerun "
        "run-charuco-homography-scan to get the current layout."
    )
    return legacy_dir


def gather_matching_corners(
    camera_dirs: dict[str, Path],
    visualization_dir: Path | None = None,
    num_workers: int = -1,
    noise_threshold_px: float = 1.0,
) -> dict:
    """
    Gather matching ChArUco corners from the behavior, calcium, and fiducial camera
    images. Groups multiple frames at the same stage position and rejects noisy
    detections.

    Args:
        camera_dirs: Image directory of each camera (see `find_camera_dirs`)
        visualization_dir: Optional directory to save detection visualizations
        num_workers: Number of parallel workers (-1 for all CPUs)
        noise_threshold_px: Maximum allowed deviation from median detection (pixels)

    Returns:
        Dictionary with stage positions as keys and matching corners as values
    """
    cameras = list(camera_dirs)

    # Clean visualization directories if they exist (to avoid confusion with old visualizations)
    if visualization_dir is not None:
        for camera in cameras:
            viz_dir = visualization_dir / CAMERAS[camera].folder
            if viz_dir.exists():
                for file in viz_dir.iterdir():
                    if file.is_file():
                        file.unlink()

    # Group images by stage position
    print("Grouping images by stage position...")
    by_pos = {
        camera: group_images_by_position(camera_dirs[camera], CAMERAS[camera].extension)
        for camera in cameras
    }

    # Find common positions
    common_positions = set.intersection(*(set(pos) for pos in by_pos.values()))

    if len(common_positions) == 0:
        raise ValueError("No matching stage positions found between the cameras!")

    total_frames = sum(len(by_pos["behavior"][pos]) for pos in common_positions)
    print(
        f"Found {len(common_positions)} stage positions with {total_frames} total frames"
    )

    # Process all stage positions in parallel
    print(
        f"Processing {len(common_positions)} stage positions with {num_workers} workers..."
    )
    results = Parallel(n_jobs=num_workers, backend="loky")(
        delayed(process_stage_position)(
            stage_key,
            {camera: by_pos[camera][stage_key] for camera in cameras},
            visualization_dir,
            noise_threshold_px,
        )
        for stage_key in tqdm(
            sorted(common_positions), desc="Processing stage positions"
        )
    )
    matching_data = {
        stage_key: data for stage_key, data in results if stage_key is not None
    }

    # Report cameras that see the board mirrored. Mirroring comes from the optics,
    # so it must be the same at all positions; otherwise detection went wrong.
    for camera in cameras:
        num_mirrored = sum(
            data["cameras"][camera].mirrored for data in matching_data.values()
        )
        if 0 < num_mirrored < len(matching_data):
            raise ValueError(
                f"The {camera} camera sees the board mirrored at only "
                f"{num_mirrored}/{len(matching_data)} positions. Check the "
                "detections with --visualize-detections."
            )
        if num_mirrored > 0:
            print(
                f"{camera.capitalize()} camera sees the board mirrored (detected on "
                "flipped images; homographies use the saved image coordinates)"
            )

    # Print rejection statistics
    print("\n=== Noise Rejection Statistics ===")
    for camera in cameras:
        total = sum(
            data["cameras"][camera].total_detections for data in matching_data.values()
        )
        distances = [
            dist
            for data in matching_data.values()
            for dist in data["cameras"][camera].rejected_distances
        ]
        rejected = len(distances)

        if rejected > 0:
            print(f"{camera.capitalize()} camera:")
            print(f"  Total detections: {total}")
            print(f"  Rejected: {rejected} ({100 * rejected / total:.1f}%)")
            print(f"  Average rejection distance: {np.mean(distances):.3f} px")
            print(f"  Maximum rejection distance: {np.max(distances):.3f} px")
        else:
            print(f"{camera.capitalize()} camera: No detections rejected")
    print("=" * 35 + "\n")

    return matching_data


def compute_homography_from_matches(matching_data: dict, pair: HomographyPair) -> tuple:
    """
    Compute homography matrix from matching corners across multiple images.

    Args:
        matching_data: Dictionary with matching corners data
        pair: The homography to fit

    Returns:
        Tuple of (homography_matrix, inlier_mask, all_src_pts, all_dst_pts)
    """
    # Collect all matching points
    all_src_pts = []
    all_dst_pts = []

    for data in matching_data.values():
        for src_corner, dst_corner in data["matches"].get(pair.forward_key, []):
            all_src_pts.append(src_corner)
            all_dst_pts.append(dst_corner)

    all_src_pts = np.array(all_src_pts)
    all_dst_pts = np.array(all_dst_pts)

    print(f"Total {pair.src}/{pair.dst} matching corners collected: {len(all_src_pts)}")

    # Compute homography using RANSAC
    H, inliers = cv2.findHomography(
        all_src_pts,
        all_dst_pts,
        method=cv2.RANSAC,
    )
    num_inliers = np.sum(inliers)
    print(
        f"Inliers: {num_inliers}/{len(all_src_pts)} ({100 * num_inliers / len(all_src_pts):.1f}%)"
    )

    return H, inliers, all_src_pts, all_dst_pts


def visualize_homography_quality(
    H: np.ndarray,
    inliers: np.ndarray,
    behavior_pts: np.ndarray,
    muscle_pts: np.ndarray,
    output_path: Path,
    n_points_to_show: int = 500,
    src_name: str = "behavior",
    dst_name: str = "calcium",
) -> None:
    """Visualize the quality of the homography fit from the src_name camera
    (behavior_pts) to the dst_name camera (muscle_pts)."""
    # Transform behavior points using homography
    behavior_pts_homogeneous = np.hstack(
        [behavior_pts, np.ones((len(behavior_pts), 1))]
    )
    transformed_pts = (H @ behavior_pts_homogeneous.T).T
    transformed_pts = transformed_pts[:, :2] / transformed_pts[:, 2:3]

    # Compute reprojection errors
    errors = np.linalg.norm(transformed_pts - muscle_pts, axis=1)

    # Create visualization with 2 rows
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))

    # Plot 1: Scatter of errors
    ax = axes[0, 0]
    inlier_mask = inliers.flatten().astype(bool)
    ax.scatter(
        range(len(errors)),
        errors,
        c=["green" if inlier else "red" for inlier in inlier_mask],
        alpha=0.6,
        s=10,
    )
    ax.set_xlabel("Point index")
    ax.set_ylabel("Reprojection error (pixels)")
    ax.set_title("Reprojection Errors")
    ax.legend()
    ax.grid(True, alpha=0.3)

    # Plot 2: Histogram of errors
    ax = axes[0, 1]
    ax.hist(errors[inlier_mask], bins=30, alpha=0.7, color="green", label="Inliers")
    ax.hist(errors[~inlier_mask], bins=30, alpha=0.7, color="red", label="Outliers")
    ax.set_xlabel("Reprojection error (pixels)")
    ax.set_ylabel("Count")
    ax.set_title("Error Distribution")
    ax.legend()
    ax.grid(True, alpha=0.3)

    # Plot 3: Error statistics
    ax = axes[0, 2]
    stats_text = f"""
    Total points: {len(errors)}
    Inliers: {np.sum(inlier_mask)} ({100 * np.sum(inlier_mask) / len(errors):.1f}%)
    Outliers: {np.sum(~inlier_mask)} ({100 * np.sum(~inlier_mask) / len(errors):.1f}%)
    
    Inlier errors:
      Mean: {np.mean(errors[inlier_mask]):.3f} px
      Median: {np.median(errors[inlier_mask]):.3f} px
      Std: {np.std(errors[inlier_mask]):.3f} px
      Max: {np.max(errors[inlier_mask]):.3f} px
    """
    ax.text(
        0.1,
        0.5,
        stats_text,
        fontsize=11,
        family="monospace",
        verticalalignment="center",
    )
    ax.axis("off")
    ax.set_title("Statistics")

    show_indices = np.random.choice(
        len(errors), size=min(n_points_to_show, len(errors)), replace=False
    )
    selected_inlier_mask = inlier_mask[show_indices]

    # Plot 4: Spatial distribution in behavior camera
    ax = axes[1, 0]
    scatter = ax.scatter(
        behavior_pts[show_indices, 0],
        behavior_pts[show_indices, 1],
        c=errors[show_indices],
        cmap="RdYlGn_r",
        s=4,
        alpha=0.7,
    )
    # Mark outliers with red circles
    if np.any(~selected_inlier_mask):
        ax.scatter(
            behavior_pts[show_indices][~selected_inlier_mask, 0],
            behavior_pts[show_indices][~selected_inlier_mask, 1],
            facecolors="none",
            edgecolors="red",
            s=10,
            linewidths=2,
            label="Outliers",
        )
    ax.set_xlabel("X (pixels)")
    ax.set_ylabel("Y (pixels)")
    ax.set_title(f"Spatial Distribution ({src_name.capitalize()} Camera)")
    ax.invert_yaxis()  # Image coordinates have y=0 at top
    ax.grid(True, alpha=0.3)
    cbar = plt.colorbar(scatter, ax=ax)
    cbar.set_label("Reprojection error (px)")
    if np.any(~inlier_mask):
        ax.legend()

    # Plot 5: Spatial distribution in muscle camera
    ax = axes[1, 1]
    scatter = ax.scatter(
        muscle_pts[show_indices, 0],
        muscle_pts[show_indices, 1],
        c=errors[show_indices],
        cmap="RdYlGn_r",
        s=4,
        alpha=0.7,
        vmin=0,
        vmax=10,
    )
    # Mark outliers with red circles
    if np.any(~selected_inlier_mask):
        ax.scatter(
            muscle_pts[show_indices][~selected_inlier_mask, 0],
            muscle_pts[show_indices][~selected_inlier_mask, 1],
            facecolors="none",
            edgecolors="red",
            s=10,
            linewidths=2,
            label="Outliers",
        )
    ax.set_xlabel("X (pixels)")
    ax.set_ylabel("Y (pixels)")
    ax.set_title(f"Spatial Distribution ({dst_name.capitalize()} Camera)")
    ax.invert_yaxis()  # Image coordinates have y=0 at top
    ax.grid(True, alpha=0.3)
    cbar = plt.colorbar(scatter, ax=ax)
    cbar.set_label("Reprojection error (px)")
    if np.any(~inlier_mask):
        ax.legend()

    # Plot 6: Error vectors (showing direction of errors)
    ax = axes[1, 2]

    # Plot transformed behavior points and actual muscle points
    ax.scatter(
        muscle_pts[show_indices, 0],
        muscle_pts[show_indices, 1],
        c="blue",
        s=10,
        alpha=0.5,
        label=f"Actual ({dst_name})",
    )
    ax.scatter(
        transformed_pts[show_indices, 0],
        transformed_pts[show_indices, 1],
        c="orange",
        s=10,
        alpha=0.5,
        label=f"Transformed ({src_name}→{dst_name})",
    )

    # Draw error vectors for subset of points
    for idx in show_indices:
        if inlier_mask[idx]:
            color = "green"
            alpha = 0.3
        else:
            color = "red"
            alpha = 0.8
        ax.arrow(
            transformed_pts[idx, 0],
            transformed_pts[idx, 1],
            muscle_pts[idx, 0] - transformed_pts[idx, 0],
            muscle_pts[idx, 1] - transformed_pts[idx, 1],
            head_width=5,
            head_length=5,
            fc=color,
            ec=color,
            alpha=alpha,
            length_includes_head=True,
        )

    ax.set_xlabel("X (pixels)")
    ax.set_ylabel("Y (pixels)")
    ax.set_title(f"Error Vectors (showing {len(show_indices)} points)")
    ax.invert_yaxis()
    ax.grid(True, alpha=0.3)
    ax.legend()
    ax.set_aspect("equal", adjustable="datalim")

    plt.tight_layout()
    fig.savefig(output_path, dpi=150, bbox_inches="tight")
    plt.close(fig)

    print(f"Homography quality visualization saved to {output_path}")


def fit_homography(
    profile_dir: Annotated[str, tyro.conf.arg(aliases=["-p"])] = "~/Spotlight/default/",
    visualize_detections: bool = False,
    num_workers: int = -1,
    noise_threshold_px: float = 1.0,
) -> None:
    """
    Fit homography transformations between the behavior and calcium cameras and
    between the fiducial and calcium cameras using a ChArUco board.
    Processes multiple frames at each stage position and rejects noisy detections.

    Args:
        profile_dir: Path to the profile directory
        visualize_detections: Whether to visualize ChArUco detections
        num_workers: Number of parallel workers (-1 for all CPUs, 1 for no parallelization)
        noise_threshold_px: Maximum allowed deviation from median detection (pixels)
    """
    print("Fitting camera homographies...")

    # Expand profile directory
    profile_dir = Path(profile_dir).expanduser()

    # Check if calibration images exist
    calibration_image_dir = profile_dir / "calibration/charuco_homography_scan"
    if not calibration_image_dir.exists():
        raise FileNotFoundError(
            f"Directory {calibration_image_dir} does not exist. "
            "Run calibration scan first."
        )

    # Create output directories
    output_dir = profile_dir / "calibration/model/homography_consensus"
    output_dir.mkdir(parents=True, exist_ok=True)

    visualization_dir = None
    if visualize_detections:
        visualization_dir = profile_dir / "calibration/charuco_detection"
        visualization_dir.mkdir(parents=True, exist_ok=True)
    # Gather matching corners
    camera_dirs = find_camera_dirs(calibration_image_dir)
    print("Detecting ChArUco corners in image groups...")
    matching_data = gather_matching_corners(
        camera_dirs,
        visualization_dir=visualization_dir,
        num_workers=num_workers,
        noise_threshold_px=noise_threshold_px,
    )

    if len(matching_data) == 0:
        raise ValueError("No matching corners found in any stage position!")

    total_frames = sum(data["num_frames"] for data in matching_data.values())
    print(
        f"Found {len(matching_data)} usable stage positions from {total_frames} frames"
    )

    # Image sizes (width, height) and muscle camera ROIs at scan time. The
    # homographies are only valid for recordings with the same ROIs.
    cameras = list(camera_dirs)
    image_sizes = {}
    for camera, camera_dir in camera_dirs.items():
        sample_path = next(camera_dir.glob(f"*{CAMERAS[camera].extension}"))
        height, width = cv2.imread(str(sample_path), cv2.IMREAD_UNCHANGED).shape[:2]
        image_sizes[camera] = [width, height]

    roi_path = calibration_image_dir / "muscle_camera_roi.yaml"
    muscle_camera_roi = None
    if roi_path.exists():
        with open(roi_path) as f:
            muscle_camera_roi = yaml.safe_load(f)
    else:
        print(
            f"Warning: {roi_path} not found (scan predates it). The muscle camera "
            "ROIs will not be recorded with the homography."
        )

    homography_results = {
        "metadata": {
            "description": "Homography transformations between the behavior, "
            "calcium, and fiducial cameras",
            "created": datetime.now().isoformat(timespec="seconds"),
            "num_stage_positions": len(matching_data),
            "num_total_frames": total_frames,
            "noise_threshold_px": noise_threshold_px,
            "image_sizes": image_sizes,
            "muscle_camera_roi": muscle_camera_roi,
        },
    }

    for pair in HOMOGRAPHY_PAIRS:
        src, dst = pair.src, pair.dst
        forward_key, inverse_key = pair.forward_key, pair.inverse_key
        if src not in cameras or dst not in cameras:
            continue

        # Compute homography and its inverse
        print(f"Computing {forward_key} homography...")
        H, inliers, src_pts, dst_pts = compute_homography_from_matches(
            matching_data, pair
        )
        H_inv = np.linalg.inv(H)

        # Visualize quality
        visualize_homography_quality(
            H,
            inliers,
            src_pts,
            dst_pts,
            output_dir / f"homography_quality_{forward_key}.png",
            src_name=src,
            dst_name=dst,
        )

        homography_results[forward_key] = {
            "matrix": H.tolist(),
            "description": f"Homography matrix to transform {src} camera "
            f"coordinates to {dst} camera coordinates",
            "num_matching_points": len(src_pts),
            "num_inliers": int(np.sum(inliers)),
            "inlier_percentage": float(100 * np.sum(inliers) / len(src_pts)),
        }
        homography_results[inverse_key] = {
            "matrix": H_inv.tolist(),
            "description": f"Homography matrix to transform {dst} camera "
            f"coordinates to {src} camera coordinates",
        }
        print(f"Homography matrix ({forward_key}):")
        print(H)

    # Visualize exclusion zone
    exclusion_viz_path = output_dir / "exclusion_zone.png"
    visualize_exclusion_zone(matching_data, exclusion_viz_path, noise_threshold_px)

    results_path = output_dir / "homography_result.yaml"
    with open(results_path, "w") as f:
        yaml.dump(homography_results, f, default_flow_style=False, sort_keys=False)

    print(f"\nHomography results saved to {results_path}")


def main():
    tyro.cli(fit_homography)
