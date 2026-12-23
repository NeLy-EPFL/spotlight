#include "recorder/common/camera_session.h"

#include <chrono>

#include <spdlog/spdlog.h>

namespace {
// How long to wait for each camera to be ready
constexpr auto camera_ready_timeout = std::chrono::seconds(60);
// Polling interval while waiting for the cameras
constexpr auto camera_ready_poll_interval = std::chrono::milliseconds(100);
// Time given to the acquisition threads to leave their loops when stopping
constexpr auto thread_exit_wait = std::chrono::seconds(1);

// Poll `is_ready` until it returns true, or throw after camera_ready_timeout.
template <typename Predicate>
void wait_until_ready(const char *camera_name, Predicate is_ready) {
    auto deadline = std::chrono::steady_clock::now() + camera_ready_timeout;
    while (!is_ready()) {
        if (std::chrono::steady_clock::now() > deadline) {
            throw std::runtime_error(
                fmt::format("Timed out waiting for the {} camera", camera_name));
        }
        std::this_thread::sleep_for(camera_ready_poll_interval);
    }
    spdlog::info("{} camera ready", camera_name);
}
} // namespace

CameraSession::CameraSession(
    const RecorderConfig &recorder_config,
    const std::filesystem::path &profile_dir,
    const MuscleCameraROIs &muscle_rois,
    int sync_ratio,
    bool illumination_on)
    : program_state_(std::make_shared<ProgramState>()),
      programmed_stop_(std::make_shared<ProgrammedStop>()),
      behavior_recording_state_(std::make_shared<BehaviorRecordingState>()),
      muscle_recording_state_(std::make_shared<MuscleRecordingState>()),
      illumination_on_(illumination_on) {
    behavior_recording_state_->latest_frame_holder =
        std::make_shared<LatestFrame>();

    spdlog::info("Starting camera acquisition threads");
    behavior_thread_ = std::thread(
        behavior_image_acquirer,
        recorder_config,
        behavior_recording_state_,
        program_state_,
        programmed_stop_);
    muscle_thread_ = std::thread(
        muscle_image_acquirer,
        muscle_rois,
        recorder_config,
        profile_dir.string(),
        spdlog::get_level(),
        muscle_recording_state_,
        program_state_,
        programmed_stop_);

    // The destructor doesn't run if the constructor throws, so stop here
    try {
        wait_for_cameras();
        arduino_communication_ = initialize_triggering_with_default_params(
            recorder_config,
            muscle_recording_state_->muscle_camera.load()
                ->get_num_lines_scanned(),
            sync_ratio,
            /*muscle_imaging_on=*/true);
        if (illumination_on_) {
            arduino_communication_->set_illumination(true);
        }
    } catch (...) {
        stop();
        throw;
    }
}

CameraSession::~CameraSession() { stop(); }

void CameraSession::wait_for_cameras() const {
    wait_until_ready("Behavior", [this]() {
        std::shared_ptr<BehaviorCamera> camera =
            behavior_recording_state_->behavior_camera.load();
        return camera && camera->is_ready();
    });
    wait_until_ready("Muscle", [this]() {
        return muscle_recording_state_->muscle_camera.load() != nullptr;
    });
}

void CameraSession::stop() noexcept {
    try {
        spdlog::info("Stopping camera acquisition threads");
        program_state_->to_quit.store(true);
        std::this_thread::sleep_for(thread_exit_wait);
        if (std::shared_ptr<BehaviorCamera> behavior_camera =
                behavior_recording_state_->behavior_camera.load()) {
            behavior_camera->stop();
            std::this_thread::sleep_for(thread_exit_wait);
            behavior_recording_state_->behavior_camera.store(nullptr);
        }
        muscle_recording_state_->muscle_camera.store(nullptr);
        if (behavior_thread_.joinable()) {
            behavior_thread_.join();
        }
        if (muscle_thread_.joinable()) {
            muscle_thread_.join();
        }
        spdlog::info("Camera acquisition threads stopped");

        // The protocol has no "stop triggering" command, so switch the blue
        // excitation light off, then close the link.
        if (arduino_communication_) {
            spdlog::info("Switching off excitation and closing Arduino link");
            arduino_communication_->stop_excitation();
            if (illumination_on_) {
                arduino_communication_->set_illumination(false);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            arduino_communication_->stop_communication();
            arduino_communication_.reset();
        }
    } catch (const std::exception &e) {
        spdlog::error("Error while stopping the cameras: {}", e.what());
    }
}
