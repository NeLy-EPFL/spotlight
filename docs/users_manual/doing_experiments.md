# Doing experiments

**Tl;dr: run `source init-spotlight.sh` and follow on-screen instructions.** This activates the Python virtual environment for the tools in `python/` and remembers which profile and arena directories to use.

Alternatively, run `align-cameras`, `run-arena-registration-scan`, and `run-spotlight` with arguments specifying the profile and arena directories: e.g., `run-spotlight -p ~/Spotlight/profiles/default -a ~/Spotlight/arenas/arena146x146`. Activate the Python virtual environment manually (`python/`) before running `fit-arena-registration`.

---

## Step 1: Align cameras

> [!IMPORTANT]
> Muscle imaging only. Skip this step if you are recording behavior only.

Aligns the behavior camera, the two muscle camera (calcium and fiducial) FOVs, and the blue excitation light spot. Redo this step if cameras or the LED are physically moved.

`align-cameras` opens one window with the behavior camera (left) and the calcium and fiducial cameras' full frames (middle and right), each titled above the image. Under each muscle image, a histogram with a range slider sets its display intensity range: drag the blue (min) and orange (max) handles until the image is visible. The initial range comes from `align_cameras_display_vmin`/`align_cameras_display_vmax` in the recorder config.

1. Place the bullseye target on the arena (corner arrow aligned with the arrow on the arena holder) and put the acrylic plate on top.
2. Move the stages (Zaber knobs) so the bullseye is centered in the behavior camera view.
3. Physically adjust the blue LED (position, distance, lenses) so it is centered on the bullseye at an appropriate spot size (use the radius markers in the muscle images).
4. Physically adjust both muscle cameras to roughly align to the bullseye.
5. If the stage moved during steps 3–4, re-center the behavior camera on the bullseye.
6. Click the center of the bullseye in each muscle camera's image. A red dot marks the click; a blue rectangle shows the nearest feasible FOV (PCO camera requires boundaries at multiples of 32 px × 8 px).
7. Verify both blue rectangles are fully within the displayed images; physically adjust the muscle cameras if not.
8. Click **Save ROIs**. A dialog confirms where the ROIs were saved: `muscle_camera_roi.yaml` in the profile directory, with one section per camera (`calcium`, `fiducial`). **Cancel** closes the program without changing the ROI files.


## Step 2: Run arena registration scan and fit arena registration model

> [!IMPORTANT]
> Prerequisite: `mapping_board.pdf` must be printed at 100% scale and placed in the arena. See [Arenas](custom_arena.md).

Calibrates the mapping between camera pixels, stage positions, and physical arena coordinates. Redo if the arena or camera setup changes.

1. Run `run-arena-registration-scan`. A live preview opens with crosshairs. Move the stages so the DataMatrix barcode (center of the board) is roughly centered under the crosshairs, then press **ENTER**. The program verifies the board matches the arena metadata, then automatically visits each AprilTag (a few minutes for arena146x146).
2. Fit the registration model by running `fit-arena-registration`. This writes `model/calibration_result.yaml` and `model/diagnostics.png` to the arena directory. Check the diagnostics: a good fit has RMSE ≲ 0.1 mm and R² ≈ 1.0. See [Arena registration](../developers_manual/arena_registration.md) for details.


## Step 3: Collect experimental recordings

Run `run-spotlight`. Add `--no-muscle` to run without the muscle cameras (e.g. when they are not connected); muscle imaging is then unavailable. In the GUI, configure:

- **Recording parameters** (top): behavior FPS, exposure time, and (if muscle imaging) sync ratio and muscle exposure. These take effect at the start of the next recording.
- **Muscle preview**: enable with the **Enable** checkbox. When enabled, both cameras record. The preview overlays the calcium camera (green), the fiducial camera (red), and the behavior camera (blue), each toggled with its checkbox (calcium and fiducials on by default). The images are not registered yet: the fiducial and behavior images are only centered on the calcium image. The two histograms under the preview set the display intensity range of the green and red channels.
- **Save directory**: set before starting. If the directory exists and is non-empty, you will be prompted to overwrite, auto-increment, or cancel.
- **Experiment protocol** (optional): a `;`-separated string of `<frameIdx>/<channel>/<op>` steps for scheduled optogenetic channel switching and automatic stop. "Channel" can be `ch2` or `ch3` reflecting to channels 2 and 3 on the CCS light controller (channel 1 is already occupied by the IR illumination LED). "Op" can be `on` (switching light on), `off` (switching light off), or `stop` (stopping recording). For `stop`, set the channel to `x` as the operation is global. Leave the textbox blank for an open recording, where the user clicks "Stop" manually to stop recording. Valid examples of the experiment protocol string are:
  - `900/x/stop` — record 900 behavior frames, then stop.
  - `300/ch2/on;600/ch2/off;900/x/stop` — turn channel 2 on at frame 300, off at 600, stop at 900.

Then, click **Start recording**. Click **Stop** when done (or let the protocol stop automatically).

### Recording directory layout

```
<save_dir>/
├── behavior_images/         # behavior_frame_*.jpg  (pseudo-BGR JPEGs)
├── muscle_images/           # muscle_frame_*_{calcium,fiducial}.tif, muscle_frame_*.csv (muscle imaging only)
├── stage_position/
│   └── stage_position.csv
└── metadata/
    ├── experiment_parameters.yaml
    ├── recorder_config.yaml
    ├── calibration_parameters_behavior.yaml
    └── muscle_camera_roi.yaml   # both muscle cameras' ROIs (unless --no-muscle)
```

Behavior frames are stored as *pseudo-BGR* JPEGs (three consecutive monochrome frames packed into the three color channels). `postprocess-recording` unpacks them.

Each muscle frame is a pair of 16-bit TIFFs, one per muscle camera (`_calcium` and `_fiducial`), plus a CSV with one row of timing metadata per camera (see [Data acquisition](../developers_manual/data_acquisition.md#two-muscle-cameras)).


## Step 4: Postprocessing

```bash
postprocess-recording <save_dir>/
```

The pipeline:
1. Interpolates stage positions at behavior-frame timestamps.
2. Unpacks the behavior frames, localizes the fly in each with a small neural network, and rotates and crops each frame so the fly is centered on the thorax and upright (`--alignment.mode aligned`, the default). `fullsize` keeps the uncropped frames instead, and `both` saves both videos.
3. Optionally runs 2D pose estimation on the cropped frames (`--pose2d.enabled`), then inverse kinematics (`--inverse-kinematics.enabled`) and a physics replay in FlyGym (`--physics-replay.enabled`).
4. Warps the muscle frames onto the behavior frames, if the recording has any (`--muscle.mode auto`, the default): calcium frames to `aligned_calcium_images.h5` and fiducial frames to `aligned_fiducial_images.h5` (`fullsize_*` with `--alignment.mode fullsize`). The fiducial frames are skipped if the homography has no `fiducial_to_calcium` (see [Camera homography](../developers_manual/camera_homography.md)). Muscle frames dropped mid-recording are detected from timestamp gaps, so later frames stay paired with the right behavior frames; the gaps left by the periodic muscle camera re-syncs are recognized because the behavior camera pauses too, and are not counted as drops.
5. Saves overlays of evenly spaced muscle frames (`--muscle.num-overlay-samples`, default 10) to check the homographies: behavior (red) with calcium (green) in `aligned_muscle_behavior_overlay_samples/`, and calcium (green) with fiducial (magenta) in `aligned_calcium_fiducial_overlay_samples/` (`fullsize_*` with `--alignment.mode fullsize`). Edges should coincide; colored fringes on one side mean a misalignment.
6. Generates a summary video for inspection (`summary_video.mp4`; `--summary-video.enabled`, the default). Its muscle panel shows the calcium and fiducial frames in the same green/magenta overlay.

Output is written to `<save_dir>/postprocessed/`. `--start-from` reruns the later stages on the outputs of a previous run. Run `postprocess-recording --help` for all options.

To postprocess many recordings on a SLURM cluster (e.g. SCITAS), list their directories in a manifest file (one per line), then run:

```bash
postprocess-on-scitas manifest.txt [postprocess-recording options...]
```

It checks the recordings, asks how to split the work into jobs and what resources to request, and writes a job array script and a copy of the manifest to a work directory; check the script and submit it with `sbatch` yourself. Each recording is processed on the compute node's local disk: data folders that only exist as zip files (`metadata.zip`, `behavior_images.zip`, etc.) are decompressed there, and the resulting `postprocessed/` replaces the one in the recording directory. Recordings that fail are listed in `failed_trials.txt` in the work directory, which can be used as the manifest for a rerun.
