#pragma once

#include <AP_Arming/AP_Arming.h>
#include <AC_Fence/AC_Fence.h>

/*
  a rover-specific arming class
 */
class AP_Arming_Rover : public AP_Arming
{
public:

    AP_Arming_Rover() : AP_Arming() { }

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Arming_Rover);

    bool pre_arm_checks(bool report) override;
    bool arm_checks(AP_Arming::Method method) override;
    bool rc_calibration_checks(const bool display_failure) override;
    bool gps_checks(bool display_failure) override;

    bool disarm(AP_Arming::Method method, bool do_disarm_checks=true) override;
    bool arm(AP_Arming::Method method, bool do_arming_checks=true) override;

    void update_soft_armed();
    bool mx_can_armable(uint8_t index) const override;
    bool gvcp_output_enabled() const;
    void gvcp_startup();
    void gvcp_monitor();
    void gvcp_cancel_restart() { _gvcp_request = GVCPRequest::None; }

private:
    enum class GVCPRequest : uint8_t { Boot, None };
    GVCPRequest _gvcp_request = GVCPRequest::Boot;
    bool _boot_counting = false;
    bool _boot_arm_call = false;
    uint32_t _boot_ready_ms = 0;
    const char *_gvcp_alarm = nullptr;
    uint8_t _cancel_code = 0;
    uint8_t _why_code = 255;
    uint8_t _reported_cancel = 255;
    uint32_t _diag_ms = 0;
    uint32_t _diag_repeat_ms = 0;
    uint32_t _rover_report_ms = 0;
    bool _rover_reported = false;
    void report_gvcp(uint32_t now);
    uint32_t _gvcp_notice_ms = 0;

protected:
    // the following check functions do not call into AP_Arming
    bool oa_check(bool report);
    bool parameter_checks(bool report);
    bool mode_checks(bool report);
    bool motor_checks(bool report);

};
