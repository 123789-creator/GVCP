#include "GVCP.h"

#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
#include <AP_CANManager/AP_CANManager.h>
#endif

extern const AP_HAL::HAL &hal;

const AP_Param::GroupInfo GVCP::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Enable local manual vehicle control
    // @Description: Enable bench input sampling and CAN STOP only; nonzero drive is locked.
    // @Values: 0:Disabled,1:Bench
    // @RebootRequired: True
    AP_GROUPINFO("ENABLE", 1, GVCP, _enable, 0),

    // @Param: THR_MIN
    // @DisplayName: Released pedal voltage
    // @Units: V
    AP_GROUPINFO("THR_MIN", 2, GVCP, _thr_min, 0.0f),

    // @Param: THR_MAX
    // @DisplayName: Fully pressed pedal voltage
    // @Units: V
    AP_GROUPINFO("THR_MAX", 3, GVCP, _thr_max, 0.0f),

    // @Param: IQ_MAX
    // @DisplayName: Maximum preview phase current
    // @Description: Per motor. No nonzero current is transmitted by this build.
    // @Units: A
    // @Range: 0 400
    AP_GROUPINFO("IQ_MAX", 4, GVCP, _iq_max, 0.0f),

    // @Param: IQ_SLEW
    // @DisplayName: Preview current rise rate
    // @Description: Maximum rise of requested current in amperes per second
    // @Range: 1 400
    AP_GROUPINFO("IQ_SLEW", 5, GVCP, _iq_slew, 100.0f),

    AP_GROUPEND
};

GVCP::GVCP()
{
    AP_Param::setup_object_defaults(this, var_info);
}

void GVCP::init()
{
    _enabled = _enable != 0;
    if (!_enabled) {
        return;
    }
#if defined(HAL_GVCP_THR_PIN) && defined(HAL_GVCP_FWD_PIN) && defined(HAL_GVCP_REV_PIN)
    _throttle_source = hal.analogin->channel(HAL_GVCP_THR_PIN);
    if (_throttle_source != nullptr &&
        hal.gpio->valid_pin(HAL_GVCP_FWD_PIN) && hal.gpio->valid_pin(HAL_GVCP_REV_PIN)) {
        hal.gpio->pinMode(HAL_GVCP_FWD_PIN, HAL_GPIO_INPUT);
        hal.gpio->pinMode(HAL_GVCP_REV_PIN, HAL_GPIO_INPUT);
        hal.gpio->write(HAL_GVCP_FWD_PIN, 0);
        hal.gpio->write(HAL_GVCP_REV_PIN, 0);
        _inputs_ready = true;
    }
#endif
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    AP_CANManager *manager = AP_CANManager::get_singleton();
    if (manager == nullptr || !manager->register_driver(AP_CAN::Protocol::MX_CAN, &_can)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP: check CAN configuration");
    }
#endif
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GVCP bench: STOP only");
}

bool GVCP::calibrated() const
{
    // Require guard bands for pedal short-to-ground/supply detection.
    return _thr_min >= 0.2f && _thr_max <= 4.8f && _thr_max - _thr_min >= 0.5f;
}

void GVCP::read_inputs(uint32_t now)
{
#if defined(HAL_GVCP_FWD_PIN) && defined(HAL_GVCP_REV_PIN)
    if (!_inputs_ready) {
        return;
    }
    const bool forward = hal.gpio->read(HAL_GVCP_FWD_PIN);
    const bool reverse = hal.gpio->read(HAL_GVCP_REV_PIN);
    const Gear raw = forward ? (reverse ? Gear::Invalid : Gear::Forward) :
                               (reverse ? Gear::Reverse : Gear::Neutral);
    if (raw != _candidate) {
        // Remove request immediately; accept a new gear after debounce.
        _candidate = raw;
        _candidate_ms = now;
        _gear = Gear::Invalid;
        stop();
    } else if (now - _candidate_ms >= 30) {
        _gear = raw;
    }
#endif
    if (_throttle_source != nullptr) {
        _voltage = _throttle_source->voltage_average();
    }
    _throttle_valid = _inputs_ready && calibrated() && isfinite(_voltage) &&
                      _voltage >= _thr_min - 0.15f && _voltage <= _thr_max + 0.15f;
    _throttle = _throttle_valid ?
                constrain_float((_voltage - _thr_min) / (_thr_max - _thr_min), 0, 1) : 0;
    if (_throttle <= 0.02f) {
        _throttle = 0;
    }
}

void GVCP::stop()
{
    _target_current = 0;
    _ready = false;
    _zero_timing = false;
}

void GVCP::update(bool manual_mode)
{
    if (!_enabled) {
        return;
    }
    const uint32_t now = AP_HAL::millis();
    const float dt = MIN(now - _last_update_ms, 20U) * 0.001f;
    _last_update_ms = now;
    read_inputs(now);
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    _can.update();
    const bool direction_valid = _gear == Gear::Forward || _gear == Gear::Reverse;
    if (!manual_mode || !_throttle_valid || !direction_valid || !_can.healthy() ||
        !isfinite(_iq_max.get()) || _iq_max <= 0 || _iq_max > 400 ||
        !isfinite(_iq_slew.get()) || _iq_slew <= 0 || _iq_slew > 400) {
        stop();
    } else {
        // Preview requires a fresh released pedal and stopped motors after a fault or shift.
        if (!_ready) {
            if (is_zero(_throttle) && _can.stopped()) {
                if (!_zero_timing) {
                    _zero_timing = true;
                    _zero_ms = now;
                }
                _ready = now - _zero_ms >= 300;
            } else {
                _zero_timing = false;
            }
        }
        if (_ready) {
            const float desired = _iq_max * _throttle * (0.4f + 0.6f * _throttle);
            const float magnitude = MIN(desired, fabsf(_target_current) + _iq_slew * dt);
            _target_current = _gear == Gear::Forward ? magnitude : -magnitude;
        }
    }
    // Bench lock is unconditional, including force-arm and nonzero preview targets.
    if (!_can.send_stop()) {
        stop();
    }
#else
    stop();
#endif
    report(now);
}

void GVCP::report(uint32_t now)
{
    if (now - _last_report_ms < 200) {
        return;
    }
    _last_report_ms = now;
    gcs().send_named_float("GV_VOLT", _voltage);
    gcs().send_named_float("GV_THR", _throttle * 100);
    gcs().send_named_float("GV_GEAR", float(uint8_t(_gear)));
    gcs().send_named_float("GV_VALID", _throttle_valid ? 1.0f : 0.0f);
    gcs().send_named_float("GV_IQ_REQ", _target_current);
#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
    gcs().send_named_float("GV_CAN_OK", _can.healthy() ? 1.0f : 0.0f);
    gcs().send_named_float("GV_F_RPM", _can.motor(0).rpm);
    gcs().send_named_float("GV_R_RPM", _can.motor(1).rpm);
    gcs().send_named_float("GV_F_IQ", _can.motor(0).current);
    gcs().send_named_float("GV_R_IQ", _can.motor(1).current);
    gcs().send_named_float("GV_F_V", _can.motor(0).voltage);
    gcs().send_named_float("GV_R_V", _can.motor(1).voltage);
    gcs().send_named_float("GV_F_FAULT", float(_can.motor(0).faults));
    gcs().send_named_float("GV_R_FAULT", float(_can.motor(1).faults));
#endif
}
