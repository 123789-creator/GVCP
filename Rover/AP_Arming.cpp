#include "AP_Arming.h"
#include "Rover.h"
#include <SRV_Channel/SRV_Channel.h>

bool AP_Arming_Rover::mx_can_armable(uint8_t index) const
{
    return rover.g2.gvcp.owns_driver(index) && rover.g2.gvcp.can_arm();
}

// Called after the drive task has already requested STOP on invalid feedback.
void AP_Arming_Rover::gvcp_monitor()
{
    if (!rover.g2.gvcp.pedal_iq()) {
        if (rover.g2.gvcp.enabled()) { report_gvcp(AP_HAL::millis()); }
        return;
    }
    const auto &v = rover.g2.gvcp;
    if (_gvcp_request == GVCPRequest::Boot) {
        uint8_t reason = v.boot_failure();
        if (!reason && armed) { reason = 47; }
        if (!reason && SRV_Channels::get_emergency_stop()) { reason = 31; }
        if (!reason && rover.failsafe.bits != 0) { reason = 32; }
        if (!reason && v.pedal_trip()) { reason = 38; }
        if (!reason && _boot_counting) { reason = v.arm_reason(); }
        if (reason || !v.boot_auto_pending()) {
            _cancel_code = reason ? reason : 44;
            gvcp_cancel_restart();
        }
    }
    report_gvcp(AP_HAL::millis());
    // STOP is queued by GVCP before this monitor runs. Never turn this
    // latch into an automatic retry, even if a K2 fault occurs as well.
    if (rover.g2.gvcp.pedal_trip()) {
        gvcp_cancel_restart();
        if (armed) {
            disarm(Method::GVCP_LOCAL, true);
        }
        const char *msg = "speed trip: check GV_JUMP, manual arm required";
        const uint32_t stamp = AP_HAL::millis();
        if (_gvcp_alarm != msg || stamp - _gvcp_notice_ms >= 5000U) {
            _gvcp_alarm = msg;
            _gvcp_notice_ms = stamp;
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GVCP: %s", msg);
        }
        return;
    }
    const char *problem = rover.g2.gvcp.controller_error();
    const uint32_t now = AP_HAL::millis();
    if (problem != nullptr) {
        if (armed && disarm(Method::GVCP_LOCAL, true)) {
            gvcp_cancel_restart();
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GVCP: locked, manual arm required");
        }
        if (_gvcp_alarm != problem || now - _gvcp_notice_ms >= 5000U) {
            _gvcp_alarm = problem;
            _gvcp_notice_ms = now;
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "GVCP: %s", problem);
        }
    } else if (_gvcp_alarm != nullptr) {
        _gvcp_alarm = nullptr;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GVCP: both K2 online, faults clear");
    }
}

// Publish live reason and retained boot cause even if GCS connects after boot.
void AP_Arming_Rover::report_gvcp(uint32_t now)
{
    if (now - _diag_ms < 200U) { return; }
    _diag_ms = now;
    const auto &v = rover.g2.gvcp;
    const bool pending = _gvcp_request == GVCPRequest::Boot;
    if (!armed && !pending && !_cancel_code) { _cancel_code = 37; }
    uint8_t why = 0;
    if (!v.pedal_iq()) { why = 20; }
    else if (SRV_Channels::get_emergency_stop()) { why = 31; }
    else if (rover.failsafe.bits) { why = 32; }
    else if (rover.control_mode != &rover.mode_manual) { why = 30; }
    else if (armed) { why = v.drive_reason(); }
    else if (checks_to_perform == 0 || arming_required() == Required::NO) { why = 34; }
    else {
        why = v.arm_reason();
        if (!why && v.pedal_trip()) { why = 38; }
        if (!why && !AP_Notify::flags.pre_arm_check) { why = 33; }
        if (!why && pending && _boot_counting) { why = 39; }
        if (!why && !pending) { why = _cancel_code == 1 ? 1 : 47; }
    }
    const uint8_t phase = armed ? 3 : (pending ? (_boot_counting ? 2 : 1) : 0);
    gcs().send_named_float("GV_WHY", float(why));
    gcs().send_named_float("GV_CANCEL", float(_cancel_code));
    gcs().send_named_float("GV_AUTO", float(phase));
    const bool change = why != _why_code || _cancel_code != _reported_cancel;
    if ((change && (_why_code == 255 || now - _diag_repeat_ms >= 400U ||
                    _reported_cancel != _cancel_code)) ||
        ((!armed || why == 41) && now - _diag_repeat_ms >= 5000U)) {
        _why_code = why;
        _reported_cancel = _cancel_code;
        _diag_repeat_ms = now;
        if (!armed && _cancel_code && _cancel_code != 1) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GV no auto %u: %s",
                          unsigned(_cancel_code), GVCP::reason_text(_cancel_code));
        }
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GV now %u: %s", unsigned(why), GVCP::reason_text(why));
    }
}

// Called at 1 Hz after the normal Rover pre-arm checks.
void AP_Arming_Rover::gvcp_startup()
{
    if (_gvcp_request != GVCPRequest::Boot || !rover.g2.gvcp.boot_auto_pending()) {
        return;
    }
    if (armed || rover.g2.gvcp.pedal_trip() || rover.control_mode != &rover.mode_manual ||
        SRV_Channels::get_emergency_stop() || rover.failsafe.bits != 0) {
        gvcp_cancel_restart();
        return;
    }
    if (!AP_Notify::flags.pre_arm_check || !rover.g2.gvcp.can_arm()) {
        if (_boot_counting) {
            _cancel_code = rover.g2.gvcp.arm_reason();
            if (!_cancel_code) { _cancel_code = 33; }
            gvcp_cancel_restart();
        }
        return;
    }
    const uint32_t now = AP_HAL::millis();
    if (!_boot_counting) {
        _boot_counting = true;
        _boot_ready_ms = now;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP: auto arm pending in neutral");
        return;
    }
    if (now - _boot_ready_ms < 2000U) {
        return;
    }
    gvcp_cancel_restart();
    _boot_arm_call = true;
    const bool ok = arm(Method::GVCP_LOCAL, true);
    _boot_arm_call = false;
    if (ok) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP: boot armed, neutral STOP");
    } else {
        _cancel_code = 36;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GVCP: boot arm failed, manual only");
    }
}

bool AP_Arming_Rover::gvcp_output_enabled() const
{
    return armed && arming_required() != Required::NO && is_armed_and_safety_off() &&
           !SRV_Channels::get_emergency_stop() && rover.failsafe.bits == 0;
}

// perform pre_arm_rc_checks checks
bool AP_Arming_Rover::rc_calibration_checks(const bool display_failure)
{
    // set rc-checks to success if RC checks are disabled
    if (!check_enabled(ARMING_CHECK_RC)) {
        return true;
    }

    const RC_Channel *channels[] = {
        rover.channel_steer,
        rover.channel_throttle
    };
    const char *channel_names[] = {"Steer", "Throttle"};

    for (uint8_t i= 0 ; i < ARRAY_SIZE(channels); i++) {
        const RC_Channel *channel = channels[i];
        const char *channel_name = channel_names[i];
        // check if radio has been calibrated
        if (channel->get_radio_min() > RC_Channel::RC_CALIB_MIN_LIMIT_PWM) {
            check_failed(ARMING_CHECK_RC, display_failure, "%s radio min too high", channel_name);
            return false;
        }
        if (channel->get_radio_max() < RC_Channel::RC_CALIB_MAX_LIMIT_PWM) {
            check_failed(ARMING_CHECK_RC, display_failure, "%s radio max too low", channel_name);
            return false;
        }
    }
    return AP_Arming::rc_calibration_checks(display_failure);
}

// performs pre_arm gps related checks and returns true if passed
bool AP_Arming_Rover::gps_checks(bool display_failure)
{
    if (!rover.control_mode->requires_position() && !rover.control_mode->requires_velocity()) {
        // we don't care!
        return true;
    }

    // call parent gps checks
    if (!AP_Arming::gps_checks(display_failure)) {
        return false;
    }

    const AP_AHRS &ahrs = AP::ahrs();

    // always check if inertial nav has started and is ready
    char failure_msg[50] = {};
    if (!ahrs.pre_arm_check(true, failure_msg, sizeof(failure_msg))) {
        check_failed(display_failure, "AHRS: %s", failure_msg);
        return false;
    }

    // check for ekf failsafe
    if (rover.failsafe.ekf) {
        check_failed(display_failure, "EKF failsafe");
        return false;
    }

    // ensure position estimate is ok
    if (!rover.ekf_position_ok()) {
        // vehicle level position estimate checks
        check_failed(display_failure, "Need Position Estimate");
        return false;
    }

    return true;
}

bool AP_Arming_Rover::pre_arm_checks(bool report)
{
    if (armed) {
        return true;
    }

    if (rover.g2.gvcp.enabled()) {
        const char *reason = nullptr;
        if (SRV_Channels::get_emergency_stop()) {
            reason = "emergency stop active";
        } else if (rover.failsafe.bits != 0) {
            reason = "Rover failsafe active";
        } else if (rover.control_mode != &rover.mode_manual) {
            reason = "select Manual";
        } else if (checks_to_perform == 0 || arming_required() == Required::NO) {
            reason = "Rover arming checks disabled";
        } else {
            reason = rover.g2.gvcp.prearm_error();
        }
        if (reason != nullptr) {
            check_failed(report, "GVCP: %s", reason);
            return false;
        }

        // In Manual, GVCP owns both CAN axles. The legacy PWM drive stays disarmed.
        // Keep the platform and mode checks, without the sailboat or waypoint setup.
        // Reuse the existing 1 Hz pre-arm pass to surface native failure details.
        const uint32_t now = AP_HAL::millis();
        if (!_rover_reported || now - _rover_report_ms >= 5000U) {
            report = true;
            _rover_report_ms = now;
            _rover_reported = true;
        }
        return AP_Arming::pre_arm_checks(report) && mode_checks(report) && oa_check(report);
    }

    //are arming checks disabled?
    if (checks_to_perform == 0) {
        return mandatory_checks(report);
    }

    if (rover.g2.sailboat.sail_enabled() && !rover.g2.windvane.enabled()) {
        check_failed(report, "Sailing enabled with no WindVane");
        return false;
    }

    return (AP_Arming::pre_arm_checks(report)
            & motor_checks(report)
            & oa_check(report)
            & parameter_checks(report)
            & mode_checks(report));
}

bool AP_Arming_Rover::arm_checks(AP_Arming::Method method)
{
    //are arming checks disabled?
    if (checks_to_perform == 0) {
        return true;
    }
    return AP_Arming::arm_checks(method);
}

void AP_Arming_Rover::update_soft_armed()
{
    hal.util->set_soft_armed(is_armed() &&
                             hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED);
#if HAL_LOGGING_ENABLED
    AP::logger().set_vehicle_armed(hal.util->get_soft_armed());
#endif
}

/*
  arm motors
 */
bool AP_Arming_Rover::arm(AP_Arming::Method method, const bool do_arming_checks)
{
    if (rover.g2.gvcp.enabled() &&
        (!rover.g2.gvcp.pedal_iq() || !do_arming_checks || checks_to_perform == 0 ||
         arming_required() == Required::NO ||
         (method != Method::MAVLINK &&
          !(method == Method::GVCP_LOCAL && _boot_arm_call && rover.g2.gvcp.can_arm())))) {
        return false;
    }
    if (rover.g2.gvcp.pedal_trip() &&
        (method != Method::MAVLINK || armed || !rover.g2.gvcp.can_arm())) {
        return false;
    }
    if (!AP_Arming::arm(method, do_arming_checks)) {
        AP_Notify::events.arming_failed = true;
        return false;
    }

    if (method == Method::MAVLINK && rover.g2.gvcp.pedal_trip()) {
        rover.g2.gvcp.manual_arm_completed();
        _gvcp_alarm = nullptr;
    }
    gvcp_cancel_restart();
    // Set the SmartRTL home location. If activated, SmartRTL will ultimately try to land at this point
    rover.g2.smart_rtl.set_home(true);

    // initialize simple mode heading
    rover.mode_simple.init_heading();

    // save home heading for use in sail vehicles
    rover.g2.windvane.record_home_heading();

    update_soft_armed();

    send_arm_disarm_statustext("Throttle armed");

    return true;
}

/*
  disarm motors
 */
bool AP_Arming_Rover::disarm(const AP_Arming::Method method, bool do_disarm_checks)
{
    if (rover.g2.gvcp.pedal_iq()) {
        gvcp_cancel_restart();
        rover.g2.gvcp.stop();
    }
    if (!AP_Arming::disarm(method, do_disarm_checks)) {
        return false;
    }
    if (rover.control_mode != &rover.mode_auto) {
        // reset the mission on disarm if we are not in auto
        rover.mode_auto.mission.reset();
    }

    update_soft_armed();

    send_arm_disarm_statustext("Throttle disarmed");

    return true;
}

// check object avoidance has initialised correctly
bool AP_Arming_Rover::oa_check(bool report)
{
    char failure_msg[50] = {};
    if (rover.g2.oa.pre_arm_check(failure_msg, ARRAY_SIZE(failure_msg))) {
        return true;
    }

    // display failure
    if (strlen(failure_msg) == 0) {
        check_failed(report, "Check Object Avoidance");
    } else {
        check_failed(report, "%s", failure_msg);
    }
    return false;
}

// perform parameter checks
bool AP_Arming_Rover::parameter_checks(bool report)
{
    // success if parameter checks are disabled
    if (!check_enabled(ARMING_CHECK_PARAMETERS)) {
        return true;
    }

    // check waypoint speed is positive
    if (!is_positive(rover.g2.wp_nav.get_default_speed())) {
        check_failed(ARMING_CHECK_PARAMETERS, report, "WP_SPEED too low");
        return false;
    }

    return true;
}

// check if arming allowed from this mode
bool AP_Arming_Rover::mode_checks(bool report)
{
    //display failure if arming in this mode is not allowed
    if (!rover.control_mode->allows_arming()) {
        check_failed(report, "Mode not armable");
        return false;
    }
    return true;
}

// check motors are ready
bool AP_Arming_Rover::motor_checks(bool report)
{
    bool ret = rover.g2.motors.pre_arm_check(report);

#if HAL_TORQEEDO_ENABLED
    char failure_msg[50] = {};
    AP_Torqeedo *torqeedo = AP_Torqeedo::get_singleton();
    if (torqeedo != nullptr) {
        if (!torqeedo->pre_arm_checks(failure_msg, ARRAY_SIZE(failure_msg))) {
            check_failed(report, "Torqeedo: %s", failure_msg);
            ret = false;
        }
    }
#endif

    return ret;
}
