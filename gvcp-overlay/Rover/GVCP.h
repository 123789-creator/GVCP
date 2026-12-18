#pragma once

#include <AP_HAL/AP_HAL.h>
#include "BenchPermit.h"
#include <AP_Param/AP_Param.h>
#include <AP_MX_CAN/AP_MX_CAN.h>

class GVCP {
public:
    GVCP();

    void init();
    void update(bool manual_mode);
    void stop();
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
    AP_Float _thr_min;
    AP_Float _thr_max;
    AP_Float _iq_max;
    AP_Int16 _rpm_max;

    uint32_t _button_ms = 0;
    uint32_t _duration_ms = 0;
    uint32_t _presses = 0;
    float _preview_rpm = 0;
    bool _enabled = false;
    bool _inputs_ready = false;
    bool _throttle_valid = false;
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
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    bool _stop_queued = false;
    AP_MX_CAN _can;
#endif

    void read_inputs(uint32_t now);
    void report(uint32_t now);
    bool calibrated() const;
};
