#include "trigger_firmware/device_io.h"
#include "trigger_firmware/config.h"

#include <Arduino.h>

DeviceIO &DeviceIO::get_instance() {
    static DeviceIO instance;
    return instance;
}

DeviceIO::DeviceIO() {
    // Configure every owned pin before reset() drives it. The two muscle camera
    // status lines are the only inputs (their levels report the common time).
    // The board's isolation stage has its own pull-up on each status line and
    // drives it LOW when the camera's Status Expos output is undriven (camera
    // off/booting, output disabled, or cable unplugged), so the controller
    // simply waits rather than seeing spurious onsets. No internal pull is
    // needed. (With the main switch open the isolation stage is unpowered and
    // the lines read HIGH, but the controller is paused then.)
    pinMode(config::beh_cam_pin, OUTPUT);
    pinMode(config::ir_led_pin, OUTPUT);
    pinMode(config::calcium_cam_trigger_pin, OUTPUT);
    pinMode(config::fiducial_cam_trigger_pin, OUTPUT);
    pinMode(config::calcium_cam_acquire_enable_pin, OUTPUT);
    pinMode(config::fiducial_cam_acquire_enable_pin, OUTPUT);
    pinMode(config::calcium_cam_status_pin, INPUT);
    pinMode(config::fiducial_cam_status_pin, INPUT);
    pinMode(config::blue_led_pin, OUTPUT);
    pinMode(config::opto_ch2_pin, OUTPUT);
    pinMode(config::opto_ch3_pin, OUTPUT);

    // Global illumination starts off; reset() does not touch it.
    pinMode(config::illumination_pin, OUTPUT);
    digitalWrite(config::illumination_pin, LOW);

    reset();
}

void DeviceIO::reset() {
    is_beh_cam_trigger_on_ = true;
    stop_beh_cam_trigger();

    is_beh_led_on_ = true;
    turn_off_beh_led();

    is_musc_cam_trigger_on_ = true;
    stop_musc_cam_trigger();

    is_musc_acquire_enabled_ = false;
    enable_musc_acquire();

    is_musc_led_on_ = true;
    turn_off_musc_led();

    is_opto_ch2_on_ = true;
    is_opto_ch3_on_ = true;
    turn_off_opto_ch(OptoChannel::all);
}

void DeviceIO::start_beh_cam_trigger() {
    if (!is_beh_cam_trigger_on_) {
        digitalWrite(config::beh_cam_pin, HIGH);
        is_beh_cam_trigger_on_ = true;
    }
}

void DeviceIO::stop_beh_cam_trigger() {
    if (is_beh_cam_trigger_on_) {
        digitalWrite(config::beh_cam_pin, LOW);
        is_beh_cam_trigger_on_ = false;
    }
}

void DeviceIO::turn_on_beh_led() {
    if (!is_beh_led_on_) {
        digitalWrite(config::ir_led_pin, HIGH);
        is_beh_led_on_ = true;
    }
}

void DeviceIO::turn_off_beh_led() {
    if (is_beh_led_on_) {
        digitalWrite(config::ir_led_pin, LOW);
        is_beh_led_on_ = false;
    }
}

void DeviceIO::start_musc_cam_trigger() {
    if (!is_musc_cam_trigger_on_) {
        digitalWrite(config::calcium_cam_trigger_pin, HIGH);
        digitalWrite(config::fiducial_cam_trigger_pin, HIGH);
        is_musc_cam_trigger_on_ = true;
    }
}

void DeviceIO::stop_musc_cam_trigger() {
    if (is_musc_cam_trigger_on_) {
        digitalWrite(config::calcium_cam_trigger_pin, LOW);
        digitalWrite(config::fiducial_cam_trigger_pin, LOW);
        is_musc_cam_trigger_on_ = false;
    }
}

void DeviceIO::enable_musc_acquire() {
    if (!is_musc_acquire_enabled_) {
        digitalWrite(config::calcium_cam_acquire_enable_pin, HIGH);
        digitalWrite(config::fiducial_cam_acquire_enable_pin, HIGH);
        is_musc_acquire_enabled_ = true;
    }
}

void DeviceIO::disable_musc_acquire() {
    if (is_musc_acquire_enabled_) {
        digitalWrite(config::calcium_cam_acquire_enable_pin, LOW);
        digitalWrite(config::fiducial_cam_acquire_enable_pin, LOW);
        is_musc_acquire_enabled_ = false;
    }
}

bool DeviceIO::is_musc_acquire_enabled() const {
    return is_musc_acquire_enabled_;
}

bool DeviceIO::is_calcium_common_time() {
    return digitalRead(config::calcium_cam_status_pin) == HIGH;
}

bool DeviceIO::is_fiducial_common_time() {
    return digitalRead(config::fiducial_cam_status_pin) == HIGH;
}

void DeviceIO::turn_on_musc_led() {
    if (!is_musc_led_on_) {
        digitalWrite(config::blue_led_pin, HIGH);
        is_musc_led_on_ = true;
    }
}

void DeviceIO::turn_off_musc_led() {
    if (is_musc_led_on_) {
        digitalWrite(config::blue_led_pin, LOW);
        is_musc_led_on_ = false;
    }
}

bool DeviceIO::turn_on_opto_ch(OptoChannel channel) {
    switch (channel) {
    case OptoChannel::ch2:
        if (!is_opto_ch2_on_) {
            digitalWrite(config::opto_ch2_pin, HIGH);
            is_opto_ch2_on_ = true;
        }
        return true;
    case OptoChannel::ch3:
        if (!is_opto_ch3_on_) {
            digitalWrite(config::opto_ch3_pin, HIGH);
            is_opto_ch3_on_ = true;
        }
        return true;
    case OptoChannel::all:
        turn_on_opto_ch(OptoChannel::ch2);
        turn_on_opto_ch(OptoChannel::ch3);
        return true;
    }
    return false;
}

bool DeviceIO::turn_off_opto_ch(OptoChannel channel) {
    switch (channel) {
    case OptoChannel::ch2:
        if (is_opto_ch2_on_) {
            digitalWrite(config::opto_ch2_pin, LOW);
            is_opto_ch2_on_ = false;
        }
        return true;
    case OptoChannel::ch3:
        if (is_opto_ch3_on_) {
            digitalWrite(config::opto_ch3_pin, LOW);
            is_opto_ch3_on_ = false;
        }
        return true;
    case OptoChannel::all:
        turn_off_opto_ch(OptoChannel::ch2);
        turn_off_opto_ch(OptoChannel::ch3);
        return true;
    }
    return false;
}

bool DeviceIO::is_opto_ch_on(OptoChannel channel) {
    switch (channel) {
    case OptoChannel::ch2:
        return is_opto_ch2_on_;
    case OptoChannel::ch3:
        return is_opto_ch3_on_;
    case OptoChannel::all:
        return is_opto_ch2_on_ && is_opto_ch3_on_;
    }
    return false;
}

void DeviceIO::set_illumination(bool on) {
    if (on != is_illumination_on_) {
        digitalWrite(config::illumination_pin, on ? HIGH : LOW);
        is_illumination_on_ = on;
    }
}

bool DeviceIO::is_illumination_on() const {
    return is_illumination_on_;
}
