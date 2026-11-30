#pragma once

#include <filesystem>
#include <memory>

#include <QCloseEvent>
#include <QString>
#include <QTimer>
#include <QWidget>
#include <opencv2/opencv.hpp>

#include "recorder/common/gui_widgets.h"
#include "recorder/common/utils.h"

// Live view of one camera in its own window: a zoomable image (see
// ZoomableImageView) with a histogram whose range slider sets the black and
// white levels. Closing any camera window quits the program.
class CameraViewWindow : public QWidget {
  public:
    // `reorient` rotates/flips a frame into the display orientation.
    // [histogram_min, histogram_max] is the intensity range of the histogram;
    // [default_vmin, default_vmax] the initial black and white levels.
    CameraViewWindow(
        const QString &title,
        std::shared_ptr<LatestFrame> frame_holder,
        void (*reorient)(const cv::Mat &, cv::Mat &),
        int histogram_min,
        int histogram_max,
        int default_vmin,
        int default_vmax,
        QWidget *parent = nullptr);

  protected:
    void closeEvent(QCloseEvent *event) override;

  private:
    void update_image();

    std::shared_ptr<LatestFrame> frame_holder_;
    void (*reorient_)(const cv::Mat &, cv::Mat &);
    QTimer timer_;
    ZoomableImageView *view_;
    MuscleHistogramWidget *histogram_widget_;
};

// Stream the behavior (IR) camera and the calcium and fiducial cameras with the
// same triggering as run-spotlight's live preview with muscle imaging enabled,
// and show each camera in its own CameraViewWindow until one is closed.
void view_cameras(const std::filesystem::path &profile_dir);
