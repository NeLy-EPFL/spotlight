/**
 * view-cameras -- live view of the behavior (IR), calcium, and fiducial
 * cameras, each in its own window.
 *
 * Loads the recorder config from <profile_dir>/recorder_config.yaml and the
 * muscle-camera ROIs from <profile_dir>/muscle_camera_roi.yaml. The cameras are
 * triggered as in run-spotlight's live preview with muscle imaging enabled
 * (streaming frame rate and sync ratio, blue excitation light on), so the
 * muscle cameras are synchronized with each other and with the behavior
 * camera. Nothing is saved.
 *
 * In each window, the mouse wheel zooms, dragging pans, and double-clicking
 * fits the image to the window. The histogram's range slider sets the
 * window's black and white levels.
 *
 * CLI:  view-cameras -p PROFILE_DIR [OPTIONS]
 *       (see --help for details)
 */
#include "recorder/apps/view_cameras.h"

#include <QApplication>
#include <QLabel>
#include <QVBoxLayout>
#include <spdlog/spdlog.h>

#include "recorder/common/camera_session.h"
#include "recorder/common/cli.h"
#include "recorder/common/recorder_config.h"

namespace {
// Interval between display updates
constexpr int display_update_interval_ms = 40;
// Initial size of each camera window (px)
constexpr int window_width = 700;
constexpr int window_height = 750;
// Intensity range of the 8-bit behavior camera
constexpr int behavior_intensity_max = 255;
} // namespace

CameraViewWindow::CameraViewWindow(
    const QString &title,
    std::shared_ptr<LatestFrame> frame_holder,
    ReorientFunction reorient,
    int histogram_min,
    int histogram_max,
    int default_vmin,
    int default_vmax,
    QWidget *parent)
    : QWidget(parent), frame_holder_(std::move(frame_holder)),
      reorient_(std::move(reorient)) {
    setWindowTitle(title);
    resize(window_width, window_height);

    view_ = new ZoomableImageView(this);
    histogram_widget_ = new HistogramWidget(
        histogram_min, histogram_max, default_vmin, default_vmax);
    histogram_widget_->setFixedHeight(histogram_widget_height);
    QVBoxLayout *layout = new QVBoxLayout(this);
    QLabel *instructions_label = new QLabel(
        "Wheel: zoom. Drag: pan. Double-click: fit to window. Histogram "
        "handles: black (blue) and white (orange) levels.");
    instructions_label->setWordWrap(true);
    layout->addWidget(instructions_label);
    layout->addWidget(view_);
    layout->addWidget(histogram_widget_);

    connect(&timer_, &QTimer::timeout, this, [this]() { update_image(); });
    timer_.start(display_update_interval_ms);
}

void CameraViewWindow::closeEvent(QCloseEvent *event) {
    QWidget::closeEvent(event);
    QApplication::quit();
}

void CameraViewWindow::update_image() {
    // Empty until the camera delivers its first frame
    cv::Mat image = frame_holder_->get_latest_frame_data().image;
    if (image.empty()) {
        return;
    }
    cv::Mat display = histogram_widget_->update_and_normalize(image);
    reorient_(display, display);
    view_->set_image(cv_mat_to_q_image(display));
}

void view_cameras(const std::filesystem::path &profile_dir) {
    std::filesystem::path config_path = profile_dir / "recorder_config.yaml";
    spdlog::info(
        "view-cameras loading recorder configuration from {}",
        config_path.string());
    RecorderConfig recorder_config(config_path);

    // Same muscle camera ROIs as in run-spotlight. Loaded before any thread
    // starts, so that a missing ROI file ends the program cleanly.
    MuscleCameraROIs muscle_rois =
        get_muscle_camera_rois(profile_dir / "muscle_camera_roi.yaml");

    // Same triggering as run-spotlight's live preview with muscle imaging
    // enabled (see Recorder::build_streaming_params)
    CameraSession camera_session(
        recorder_config,
        profile_dir,
        muscle_rois,
        recorder_config.get_parameter<int>(
            "muscle_camera", "streaming_sync_ratio"),
        /*illumination_on=*/false);
    const std::shared_ptr<BehaviorRecordingState> &behavior_recording_state =
        camera_session.behavior_recording_state();
    const std::shared_ptr<MuscleRecordingState> &muscle_recording_state =
        camera_session.muscle_recording_state();

    // One window per camera. The muscle cameras start with the display ranges
    // of run-spotlight.
    auto get_muscle_parameter = [&recorder_config](
                                    const std::string &key,
                                    const std::string &role_name) {
        return recorder_config.get_parameter<int>(
            "muscle_camera", key + "_" + role_name);
    };
    auto make_muscle_window = [&](const QString &title,
                                  std::shared_ptr<LatestFrame> frame_holder,
                                  const std::string &role_name) {
        return std::make_unique<CameraViewWindow>(
            title,
            std::move(frame_holder),
            reorient_muscle_image,
            get_muscle_parameter("histogram_display_min", role_name),
            get_muscle_parameter("histogram_display_max", role_name),
            get_muscle_parameter("default_display_vmin", role_name),
            get_muscle_parameter("default_display_vmax", role_name));
    };
    std::unique_ptr<CameraViewWindow> calcium_window = make_muscle_window(
        "Calcium camera",
        muscle_recording_state->latest_calcium_frame_holder,
        "calcium");
    std::unique_ptr<CameraViewWindow> fiducial_window = make_muscle_window(
        "Fiducial camera",
        muscle_recording_state->latest_fiducial_frame_holder,
        "fiducial");
    std::unique_ptr<CameraViewWindow> behavior_window =
        std::make_unique<CameraViewWindow>(
            "Behavior (IR) camera",
            behavior_recording_state->latest_frame_holder,
            reorient_behavior_image,
            /*histogram_min=*/0,
            /*histogram_max=*/behavior_intensity_max,
            /*default_vmin=*/0,
            /*default_vmax=*/behavior_intensity_max);
    calcium_window->show();
    fiducial_window->show();
    behavior_window->show();
    QApplication::exec();
}

int main(int argc, char **argv) {
    CLIOptions options = parse_cli(argc, argv);
    QApplication application(argc, argv);
    spdlog::set_level(options.log_level);

    try {
        view_cameras(std::filesystem::path(expand_path(options.profile_dir)));
    } catch (const std::exception &e) {
        spdlog::critical("Fatal error: {}", e.what());
        return 1;
    }
    return 0;
}
