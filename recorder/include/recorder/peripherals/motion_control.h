#pragma once

#include <iostream>
#include <unordered_map>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>
#include <zaber/motion/ascii.h>

#include "recorder/common/recorder_config.h"
#include "recorder/common/utils.h"

namespace zmASCII = zaber::motion::ascii;

enum MotionAxis { x_axis, y_axis };

class MotionControl {
  public:
    MotionControl(const RecorderConfig &recorder_config);
    ~MotionControl();
    // acceleration is in mm/s^2; 0 means "use the device-configured
    // acceleration" set in apply_motion_stage_settings().
    void move_absolute(
        MotionAxis axis,
        double position,
        bool wait,
        double velocity,
        double acceleration = 0);
    void move_relative(
        MotionAxis axis, double relative_position, bool wait, double velocity);
    void home(MotionAxis axis, bool wait);
    // Position of both axes as (x, y), read with a single "get pos" command
    // (one round trip instead of one per axis).
    std::pair<double, double> get_xy_position();
    double get_min_position(MotionAxis axis);
    double get_max_position(MotionAxis axis);
    void wait_until_idle(MotionAxis axis);
    bool check_if_idle(MotionAxis axis);

  private:
    // Push the explicit acceleration / ramp-time / max-speed settings from the
    // config onto both Zaber axes.
    void apply_motion_stage_settings(const RecorderConfig &recorder_config);

    RecorderConfig recorder_config_;
    std::unordered_map<unsigned int, MotionAxis> serial_number_to_axis_lookup_;
    std::string serial_port_name_;
    zmASCII::Connection connection_;
    zmASCII::Device device_;
    std::unordered_map<MotionAxis, std::unique_ptr<zmASCII::Axis>>
        axis_ptr_lookup_;
    zaber::motion::Units length_unit_enum_;
    zaber::motion::Units velocity_unit_enum_;
};
