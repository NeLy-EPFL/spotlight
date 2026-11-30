/**
 * reset-stages -- home both motion stages, then move them to the middle of
 * their range.
 *
 * Loads the recorder config from <profile_dir>/recorder_config.yaml.
 *
 * CLI:  reset-stages -p PROFILE_DIR [OPTIONS]
 *       (see --help for details)
 */
#include <filesystem>

#include <spdlog/spdlog.h>

#include "recorder/common/cli.h"
#include "recorder/common/recorder_config.h"
#include "recorder/peripherals/motion_control.h"

namespace {
// Velocity of the move from home to the middle of the range (mm/s)
constexpr double centering_velocity_mm_per_s = 30;
} // namespace

void reset_stages(const std::filesystem::path &profile_dir) {
    std::filesystem::path config_path = profile_dir / "recorder_config.yaml";
    spdlog::info(
        "reset-stages loading recorder configuration from {}",
        config_path.string());
    RecorderConfig recorder_config(config_path);
    MotionControl motion_control(recorder_config);

    // Home both axes in parallel, then wait for both
    spdlog::info("Homing stages");
    motion_control.home(x_axis, false);
    motion_control.home(y_axis, false);
    motion_control.wait_until_idle(x_axis);
    motion_control.wait_until_idle(y_axis);
    spdlog::info("Homing done");

    // Move both axes to the middle of their range in parallel
    for (MotionAxis axis : {x_axis, y_axis}) {
        double center = (motion_control.get_min_position(axis) +
                         motion_control.get_max_position(axis)) /
                        2;
        spdlog::info(
            "Moving {} axis to {} mm",
            axis == x_axis ? "X" : "Y",
            center);
        motion_control.move_absolute(
            axis, center, false, centering_velocity_mm_per_s);
    }
    motion_control.wait_until_idle(x_axis);
    motion_control.wait_until_idle(y_axis);
    spdlog::info("Done");
}

int main(int argc, char **argv) {
    CLIOptions options = parse_cli(argc, argv);
    spdlog::set_level(options.log_level);

    try {
        reset_stages(std::filesystem::path(expand_path(options.profile_dir)));
    } catch (const std::exception &e) {
        spdlog::critical("Fatal error: {}", e.what());
        return 1;
    }
    return 0;
}
