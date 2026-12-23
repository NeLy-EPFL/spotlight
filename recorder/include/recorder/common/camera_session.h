#pragma once

#include <filesystem>
#include <memory>
#include <thread>

#include "recorder/common/behavior_recording.h"
#include "recorder/common/muscle_recording.h"
#include "recorder/common/recorder_config.h"
#include "recorder/peripherals/arduino_communication.h"
#include "recorder/peripherals/muscle_camera.h"

// Streams the behavior camera and both muscle cameras, with the trigger
// controller set up for muscle imaging (blue excitation light on), for the
// programs that only show or snapshot frames (align-cameras, view-cameras,
// run-charuco-homography-scan). run-spotlight does this through Recorder.
//
// The constructor starts the acquisition threads, waits until both cameras are
// ready, and starts triggering; the latest frames are then available from the
// recording states' frame holders. The destructor stops the cameras and the
// triggering (and switch the illumination off).
class CameraSession {
  public:
    // Images the muscle cameras with `muscle_rois`, and triggers them once per
    // `sync_ratio` behavior frames. With `illumination_on`, the global (white)
    // illumination is on while the session runs.
    CameraSession(
        const RecorderConfig &recorder_config,
        const std::filesystem::path &profile_dir,
        const MuscleCameraROIs &muscle_rois,
        int sync_ratio,
        bool illumination_on);
    ~CameraSession();

    CameraSession(const CameraSession &) = delete;
    CameraSession &operator=(const CameraSession &) = delete;

    const std::shared_ptr<BehaviorRecordingState> &behavior_recording_state()
        const {
        return behavior_recording_state_;
    }
    const std::shared_ptr<MuscleRecordingState> &muscle_recording_state()
        const {
        return muscle_recording_state_;
    }

  private:
    // Wait until both cameras are ready, or throw after a timeout
    void wait_for_cameras() const;
    // Stop the cameras, join their threads, and stop triggering (if started)
    void stop() noexcept;

    std::shared_ptr<ProgramState> program_state_;
    std::shared_ptr<ProgrammedStop> programmed_stop_;
    std::shared_ptr<BehaviorRecordingState> behavior_recording_state_;
    std::shared_ptr<MuscleRecordingState> muscle_recording_state_;
    std::thread behavior_thread_;
    std::thread muscle_thread_;
    std::unique_ptr<ArduinoCommunication> arduino_communication_;
    bool illumination_on_;
};
