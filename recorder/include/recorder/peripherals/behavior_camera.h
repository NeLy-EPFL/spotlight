#pragma once

#include <cassert>
#include <csignal>
#include <functional>
#include <iostream>
#include <string>
#include <tuple>

#include <EGrabber.h>
#include <opencv2/opencv.hpp>
#include <spdlog/spdlog.h>

#include "recorder/common/data_types.h"
#include "recorder/common/recorder_config.h"
#include "recorder/common/utils.h"

class BehaviorCamera {
  public:
    BehaviorCamera(
        unsigned int image_width,
        unsigned int image_height,
        unsigned int x_offset,
        unsigned int y_offset,
        const std::string &io_line,
        bool rotate_180,
        int analog_base_gain_db,
        double digital_gain);
    ~BehaviorCamera();
    void start(size_t buffer_size = 40);
    void stop();
    FrameData wait_for_one_frame();
    bool is_ready() const;

  private:
    Euresys::EGenTL gen_tl_;
    Euresys::EGrabberCameraInfo camera_;
    std::unique_ptr<Euresys::EGrabber<>> frame_grabber_ptr_;
    int image_width_;
    int image_height_;
    int x_offset_;
    int y_offset_;
    std::string io_line_;
    bool rotate_180_; // rotate each frame by 180 degrees (camera mounting)
    int analog_base_gain_db_; // 0, 6, or 12
    double digital_gain_;     // the camera's Gain feature (a factor)
    std::atomic<bool> camera_ready_flag_{false};

    // Apply the full GenICam configuration to the grabber and camera: the ROI
    // and external-trigger setup plus the base configuration ported from
    // etc/euresys_config.js. Called once by the constructor.
    void configure();

    template <typename Module>
    bool set_integer_and_check(const std::string &key, int value);

    template <typename Module>
    bool set_string_and_check(const std::string &key, const std::string &value);
};

int round_to_nearest_valid_behavior_cam_dimension(int value);

// behavior_camera.digital_gain from the recorder config (see
// recorder_config.yaml in the example profile)
double get_behavior_camera_digital_gain(const RecorderConfig &recorder_config);

std::tuple<int, int> get_centered_offsets(
    int image_width,
    int image_height,
    int full_frame_width,
    int full_frame_height);
