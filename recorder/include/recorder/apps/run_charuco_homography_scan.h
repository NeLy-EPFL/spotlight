#pragma once

// Declares run_charuco_homography_scan(profile_dir, manual_stage), which
// collects paired behavior+calcium+fiducial images for homography fitting,
// either with a motorized grid scan over a small stage region or, with
// manual_stage, at positions the user sets by moving the stage by hand.
//
// Workflow
// --------
// 1. Both cameras are started and Arduino triggering is enabled (muscle imaging
//    on).
// 2. The stage visits each position of a serpentine grid defined by
//    [homography] scan_x_center_mm, scan_y_center_mm, scan_range_mm, and
//    scan_stride_mm in recorder_config.yaml.
// 3. At each position the stage is allowed to settle (200 ms sleep +
//    configurable settling frames), then 10 frame triplets (behavior,
//    calcium, fiducial) are captured.
//    In manual mode (-m), the stage is not driven: the user moves it by hand
//    and presses Enter in a camera window to capture each position (q or ESC
//    to finish).
//    Each camera's live view is shown in its own window throughout.
// 4. Images are saved to (position index {p} starting at 1):
//      <profile_dir>/calibration/charuco_homography_scan/behavior_camera/
//          homography_scan_pos{p:03d}_frame{i}.jpg
//      <profile_dir>/calibration/charuco_homography_scan/muscle_camera/
//          homography_scan_pos{p:03d}_frame{i}.tif   (calcium)
//      <profile_dir>/calibration/charuco_homography_scan/fiducial_camera/
//          homography_scan_pos{p:03d}_frame{i}.tif
//    the muscle camera ROIs used to:
//      <profile_dir>/calibration/charuco_homography_scan/muscle_camera_roi.yaml
//    and, in a grid scan, the stage position of each index to:
//      <profile_dir>/calibration/charuco_homography_scan/stage_positions.csv
//
// After the scan, run `fit_homography.py --profile-dir <profile_dir>` to fit
// the homography model.
//
// CLI:  run-charuco-homography-scan -p PROFILE_DIR [OPTIONS]
//       (see --help for details)

#include <filesystem>

#include <spdlog/spdlog.h>

#include "recorder/common/behavior_recording.h"
#include "recorder/common/muscle_recording.h"
#include "recorder/common/recorder_config.h"
#include "recorder/common/utils.h"
#include "recorder/peripherals/arduino_communication.h"
#include "recorder/peripherals/behavior_camera.h"
#include "recorder/peripherals/motion_control.h"
#include "recorder/peripherals/muscle_camera.h"

void run_charuco_homography_scan(
    const std::filesystem::path &profile_dir, bool manual_stage);
