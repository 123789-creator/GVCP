#pragma once

#include <AP_HAL/AP_HAL.h>
#include "BenchSpeed.h"
#include <AP_CANManager/AP_CANDriver.h>

#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
// MX GED extended CAN protocol. VCU D0, bench node EF only.
class AP_MX_CAN : public AP_CANDriver {
public:
    void init(uint8_t driver_index, bool enable_filters) override;
    bool add_interface(AP_HAL::CANIface *can_iface) override;

    void update();
    bool send_stop();
    bool online() const;
    bool healthy() const;
    bool stopped() const;

    struct Motor {
        float voltage;
        float current;
        float rpm;
        uint32_t faults;
        uint32_t status1_ms;
        uint32_t status2_ms;
        bool status1_received;
        bool status2_received;
    };

    const Motor &motor(uint8_t index) const { return _motor[index]; }

private:
    AP_HAL::CANIface *_can_iface = nullptr;
    Motor _motor[2] {};
    uint8_t _heartbeat = 0;

    // 仅由受控点动状态机使用，不对 Rover 或上位机提供裸转速接口。
    BenchSpeed _jog;
    bool send_command(int16_t rpm);
    bool service_jog(const BenchSpeed::Limits &limits, bool permit);

    void handle_frame(const AP_HAL::CANFrame &frame, uint32_t timestamp_ms);
};
#endif
