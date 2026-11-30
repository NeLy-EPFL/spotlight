"""Low-level I/O helpers for the postprocessing pipeline."""

import logging
from pathlib import Path

import numpy as np
import tifffile


def read_muscle_image(path: Path | str) -> np.ndarray:
    """
    Read a raw muscle frame (16-bit, single-channel TIFF) as written by the
    recorder. Uses tifffile because recent recordings are ZSTD-compressed, which
    cv2.imread cannot decode; older LZW-compressed frames are read as well.
    """
    return tifffile.imread(path)


def find_files_per_frame_by_suffix(
    frames_dir: Path, suffix: str, stride: int = 1
) -> dict[int, Path]:
    """
    Find files in the given directory with the specified suffix and
    return a dictionary mapping frame numbers to file paths. The dictionary
    keys are sorted. This function also checks that the frame numbers are
    consecutive at the specified stride (ie. no frame is missing).
    """
    logger = logging.getLogger(__name__)
    print(f"Checking {suffix} files in {frames_dir}...")
    files = list(frames_dir.glob(f"*{suffix}"))
    files_by_frame = {}
    for file in files:
        try:
            frame_number = int(file.stem.split("_")[-1])
            files_by_frame[frame_number] = file
        except ValueError:
            logger.warning(f"Could not recognize file name '{file}'. Skipping file.")
    sorted_files_by_frame = dict(sorted(files_by_frame.items()))
    last_frame_id = list(sorted_files_by_frame.keys())[-1]
    for frame_id in range(0, last_frame_id + stride, stride):
        if frame_id not in sorted_files_by_frame.keys():
            logger.error(
                f"Frame {frame_id} is missing in the directory {frames_dir}. "
                f"Skipping it."
            )
            continue
    logger.info(
        f"Checked: {suffix} files are continuous from frame 0 to "
        f"frame {last_frame_id} in interval of {stride}."
    )

    return sorted_files_by_frame


def find_processed_calcium_images_dir(
    processed_dir: Path, align_fly: bool = True
) -> Path:
    """
    Find the warped calcium frames that `postprocess-recording --with-muscle` saved
    in a recording's `processed/` directory: `aligned_calcium_images/`, or
    `fullsize_calcium_images/` if `align_fly` is False. Recordings processed before
    the fiducial camera was added have them in `aligned_muscle_images/` (or
    `fullsize_muscle_images/`) instead; these are found too, with a warning.

    Args:
        processed_dir (Path): The recording's `processed/` directory.
        align_fly (bool): Whether the recording was processed with `align_fly`.

    Returns:
        Path: The directory of the warped calcium frames.

    Raises:
        FileNotFoundError: If neither directory exists.
    """
    prefix = "aligned" if align_fly else "fullsize"
    calcium_images_dir = Path(processed_dir) / f"{prefix}_calcium_images"
    if calcium_images_dir.is_dir():
        return calcium_images_dir
    legacy_dir = _find_legacy_processed_calcium_images_dir(processed_dir, prefix)
    if legacy_dir is not None:
        return legacy_dir
    raise FileNotFoundError(f"No processed calcium frames in {calcium_images_dir}")


def _find_legacy_processed_calcium_images_dir(
    processed_dir: Path, prefix: str
) -> Path | None:
    """The `find_processed_calcium_images_dir` result for recordings processed
    before the fiducial camera was added, when the calcium frames were saved to
    `{prefix}_muscle_images/`; None if that directory does not exist."""
    legacy_dir = Path(processed_dir) / f"{prefix}_muscle_images"
    if not legacy_dir.is_dir():
        return None
    logging.getLogger(__name__).warning(
        f"{processed_dir} has the calcium frames in the old {legacy_dir.name}/ "
        f"folder (now {prefix}_calcium_images/). Rerun postprocess-recording to "
        "get the current layout."
    )
    return legacy_dir


def check_output_path_against_alignment_flag(output_path: Path, align_fly: bool):
    """Check if the output path suggests the output is aligned when it's not, or vice
    versa. If so, log an error message."""
    logger = logging.getLogger(__name__)

    out_path_no_delim = str(output_path).replace("_", "").replace("-", "").lower()
    if align_fly and ("fullsize" in out_path_no_delim):
        logger.error(
            f"Output path ({output_path}) suggests full-size frames, "
            "but `align_fly` is True. The output frames WILL be cropped and aligned."
        )
    if (not align_fly) and ("aligned" in out_path_no_delim):
        logger.error(
            f"Output path ({output_path}) suggests aligned frames, "
            "but `align_fly` is False. The output frames WILL NOT be aligned."
        )
