# Camera homography

The camera homography maps pixels between the three cameras, so that
post-processing can warp muscle frames onto behavior frames. It is fitted from
images of a ChArUco board seen by all cameras at once, and consists of:

- **behavior → calcium** (`behavior_to_calcium`, and its inverse
  `calcium_to_behavior`), used to warp calcium frames onto behavior frames;
- **fiducial → calcium** (`fiducial_to_calcium`, and its inverse
  `calcium_to_fiducial`).

"Muscle" refers to both muscle cameras (e.g. `muscle_camera_roi.yaml` holds the ROIs of both); "calcium" and "fiducial" refer to one of them. Scans and calibrations from before the fiducial camera was added call the calcium camera "muscle" (`muscle_camera/`, `behavior_to_muscle`, `muscle_to_behavior`). They are still read, with a warning.

This is independent of [arena registration](arena_registration.md), which maps the
behavior camera to stage/arena coordinates.

Like arena registration, it is a two-program procedure: a scan
(`run-charuco-homography-scan`, C++) followed by a fit (`fit-homography`, Python).
The homography is only valid for the muscle camera ROIs it was captured with, so
redo both steps whenever `align-cameras` changes the ROIs.

## Procedure

### Step 1 — Run the scan

Place the ChArUco board under the cameras, then either let the stage scan a grid:

```bash
run-charuco-homography-scan -p ~/Spotlight/profiles/default
```

or, on a setup without motorized stages, move the stage by hand (`-m`):

```bash
run-charuco-homography-scan -p ~/Spotlight/profiles/default -m
```

- **Grid scan:** the stage visits a serpentine grid set by the `homography` section
  of `recorder_config.yaml` (`scan_x_center_mm`, `scan_y_center_mm`,
  `scan_range_mm`, `scan_stride_mm`).
- **Manual (`-m`):** for each position, move the stage, release it, then press
  **ENTER** in one of the camera windows to capture. Press `q` or **ESC** to finish.
  Cover the field of view with a few different positions.

In both modes, each camera's live view (behavior, calcium, fiducial) is shown in its
own window throughout the scan; the muscle frames are contrast-stretched for display
only.

At each position, the program waits for the stage to settle (200 ms, then drops
`scan_settling_frames` frames) and saves 10 frames from each camera to
`<profile>/calibration/charuco_homography_scan/`:

```
behavior_camera/homography_scan_pos{p}_frame{i}.jpg
calcium_camera/homography_scan_pos{p}_frame{i}.tif
fiducial_camera/homography_scan_pos{p}_frame{i}.tif
muscle_camera_roi.yaml                                 (ROIs used for the scan)
stage_positions.csv                                    (grid scan only)
```

`{p}` is the position index (`001`, `002`, ...). In a grid scan, `stage_positions.csv` records the stage position (mm) of each index; the fit itself only needs the index. The scan clears old images before starting. `fit-homography` still reads scans from before this naming, whose file names carry the stage position (`homography_scan_x{x}_y{y}_frame{i}`), and warns about the old format.

### Step 2 — Fit the homographies

```bash
fit-homography -p ~/Spotlight/profiles/default
```

For each position and camera, the fit detects the ChArUco corners in the median of
the 10 frames, rejects per-frame detections more than `--noise-threshold-px`
(default 1 px) from it, and takes the median of the remaining ones. Corners seen by
both cameras of a pair, pooled over all positions, are fitted with RANSAC
(`cv2.findHomography`). Scans that predate the fiducial camera are still accepted;
the fiducial homography is then skipped.

A camera may see the board mirrored (e.g. through an extra mirror in its light path). Mirrored ArUco markers mostly fail to decode, and the few that do get wrong IDs. The fit therefore detects corners in both the saved and the horizontally flipped median image, keeps the orientation with more corners, and maps all detections back to the saved images' coordinates. The homographies thus always refer to the images as saved by the scan (and by the recorder). Since mirroring comes from the optics, a camera must be mirrored at all positions or at none; otherwise the fit stops with an error.

Outputs in `<profile>/calibration/model/homography_consensus/`:

- `homography_result.yaml`: the matrices with per-pair fit statistics, and metadata
  including the fit date, image sizes, and the muscle camera ROIs of the scan.
- `homography_quality_<pair>.png`: reprojection errors of each fit.
- `exclusion_zone_<camera>.png`: per-corner detection scatter against the rejection
  radius.

Pass `--visualize-detections` to also save the detected corners of each position to
`<profile>/calibration/charuco_detection/`.

## Use in recordings

When a recording starts, the recorder copies `homography_result.yaml` into the
recording as `metadata/homography_parameters.yaml`. If the file is missing while
muscle imaging is enabled, the GUI asks for confirmation before recording, and the
recorder logs an error.

`postprocess-recording --with-muscle` warps the calcium frames with
`calcium_to_behavior` from that snapshot, or from `--homography-path` if given (e.g.
to apply a newer calibration), and the fiducial frames with `calcium_to_behavior`
composed with `fiducial_to_calcium`. Overlays of sample frames
(`*_2camera_overlay_samples/` and `*_calcium_fiducial_overlay_samples/` in
`processed/`) show whether each homography still matches the setup. It warns if the recording's
`metadata/muscle_camera_roi.yaml` differs from the ROIs the homography was fitted
with.
