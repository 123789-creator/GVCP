#pragma once

#include <AP_HAL/AP_HAL.h>
#include "BenchPermit.h"

#include "GVPedalJump.h"
#include <AP_Param/AP_Param.h>
#include <AP_MX_CAN/AP_MX_CAN.h>

class GVCP {
public:
    GVCP();

    void init();
    void update(bool manual_mode, bool output_enabled = false);
    // Retain the dual-drive interlock API used by Rover and GCS.
    bool pedal_iq() const { return _pedal_speed; }
    const char *controller_error() const;
    const char *prearm_error() const;
    bool can_arm() const { return prearm_error() == nullptr; }
    bool boot_auto_pending() const { return _boot_auto && _auto_arm == _boot_mode; }
    uint8_t boot_failure() const { return _boot_failure; }
    uint8_t arm_reason() const;
    uint8_t drive_reason() const;
    static const char *reason_text(uint8_t code);
    bool owns_driver(uint8_t index) const;
    void stop();
    bool pedal_trip() const { return _trip_window != 0; }
    void manual_arm_completed() { _trip_window = 0; _jump.clear(); }
    bool button_preview(float motor, float type, float percent, float seconds);

    uint16_t blocks() const;
    const char *block_reason() const { return BenchPermit::reason(blocks()); }
    bool enabled() const { return _enabled; }

    static const AP_Param::GroupInfo var_info[];

private:
    enum class Gear : uint8_t {
        Neutral,
        Forward,
        Reverse,
        Invalid
    };

    AP_Int8 _enable;
    AP_Int8 _auto_arm;
    bool _boot_auto = false;
    int8_t _boot_mode = 0;
    uint8_t _boot_failure = 0;
    uint8_t limit_reason() const;
    uint8_t feedback_reason() const;
    AP_Int8 _sync;
    bool _sync_enabled = false;
    int16_t _trim = 0;
    bool _boot_seen_pair = false;
    uint32_t _boot_ms = 0;
    AP_Float _thr_min;
    AP_Float _thr_max;
    AP_Float _iq_max;
    AP_Float _iq_start;
    AP_Float _iq_rise;
    AP_Int16 _rpm_max;
    AP_Int16 _spd_max;
    AP_Int16 _spd_acc;
    int16_t _saved_max = 0;
    int16_t _saved_acc = 0;
    float _saved_iq = 0;
    float _speed_ref = 0;
    uint32_t _split_ms = 0;
    bool _split = false;
    bool feedback_ok() const;

    uint32_t _button_ms = 0;
    uint32_t _duration_ms = 0;
    uint32_t _presses = 0;
    float _preview_rpm = 0;
    bool _enabled = false;
    bool _pedal_speed = false;
    uint32_t _last_speed_ms = 0;
    uint8_t _seen_nodes = 0;
    bool _zero_confirmed = false;
    float _last_min_v = 0;
    float _last_max_v = 0;
    bool boot_idle() const;
    bool _prearm_phase = false;
    bool speed_limits_valid() const;
    void update_pedal_speed(uint32_t now, bool manual_mode, bool output_enabled);
    bool _inputs_ready = false;
    bool _throttle_valid = false;
    bool _pedal_high = false;
    bool _latest_idle = false;
    GVPedalJump _jump;
    uint8_t _trip_window = 0;
    bool _ready = false;
    bool _zero_timing = false;
    AP_HAL::AnalogSource *_throttle_source = nullptr;
    Gear _gear = Gear::Invalid;
    Gear _candidate = Gear::Invalid;
    uint32_t _candidate_ms = 0;
    uint32_t _zero_ms = 0;
    uint32_t _last_report_ms = 0;
    float _voltage = 0;
    float _throttle = 0;
    float _target_rpm = 0;
    float _target_current = 0;
    uint32_t _no_motion_ms = 0;
    bool _timing_stall = false;
    bool _stall = false;
    void reset_ramp();
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    bool _stop_queued = false;
    AP_MX_CAN _can;
#endif

    void read_inputs(uint32_t now);
    void report(uint32_t now);
    bool calibrated() const;
};
