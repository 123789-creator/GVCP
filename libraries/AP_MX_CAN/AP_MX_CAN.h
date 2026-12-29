#pragma once

#include <AP_HAL/AP_HAL.h>
#include "BenchSpeed.h"
// CAN1 monitor, with a bounded disabled-neutral trial. K2 only in host tests.
#ifndef GVCP_K2_HOST_TEST
#define GVCP_GREEN_RX 1
#endif
#include <AP_CANManager/AP_CANDriver.h>

#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
// MX GED extended CAN protocol. GVCP D0, fixed motor addresses EF and F0.
class AP_MX_CAN : public AP_CANDriver {
public:
    void init(uint8_t driver_index, bool enable_filters) override;
    bool add_interface(AP_HAL::CANIface *can_iface) override;

    void update();
#ifdef GVCP_GREEN_RX
    uint32_t rx_frames = 0, other_frames = 0, trace_seq = 0;
    bool log_ready() const;
    void service_off(int8_t request, uint32_t now);
    uint32_t queued=0, completed=0, failures=0;
    uint8_t trial=0;
private:
    bool ready_edge=false, pending_off=false;
    uint32_t trial_start=0, last_send=0, initial_gap=0;
public:
    struct Feedback {
        uint32_t stamp[3] {};
        uint8_t seen = 0, state = 0, level = 0, life = 0, code = 0, count = 0;
        int32_t rpm = 0, nm = 0, amps = 0;
        uint16_t volts = 0;
        uint32_t change_ms = 0;
        bool advanced = false;
        uint32_t frames[3] {}, delta[3] {}, life_gap = 0;
        uint8_t motor = 0, mstat = 0, version_hi = 0, version_lo = 0;
        int16_t motor_c = 0, inverter_c = 0;
        uint16_t upper_nm = 0, resolver = 0;
        int32_t lower_nm = 0;
        int32_t period(uint8_t i, uint32_t now) const {
            return frames[i] < 2 || now - stamp[i] > (i == 2 ? 300U : 50U) ?
                -1 : int32_t(delta[i]);
        }
        int32_t age(uint8_t i, uint32_t now) const {
            if (!(seen & (1U << i))) { return -1; }
            const uint32_t dt = now - stamp[i];
            return dt > 999999U ? 999999 : int32_t(dt);
        }
    } gc;
    bool attached() const { return _can_iface && _can_iface->is_initialized() && !_can_iface->is_busoff(); }
#endif
    bool send_stop();
    bool send_iq_pair(int16_t deciamps);
    uint8_t seen_nodes() const;
    uint8_t online_nodes() const;
    bool pair_healthy() const;
    bool pair_stopped() const;
    void poll_config();
    bool config_ok() const { return _valid_config && online() && AP_HAL::millis()-_read_ms < 15000U; }
    float command_limit() const { return config_ok() ? _limit_a : -1.0f; }
    float speed_limit() const { return config_ok() ? _limit_rpm : -1.0f; }
    bool online(uint8_t index = 0) const;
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
    bool queue_command(uint8_t node, uint16_t current, uint16_t speed, uint8_t mode, uint8_t heartbeat);
    bool service_jog(const BenchSpeed::Limits &limits, bool permit);

    // 仅用于显示，不能作为运行许可。
    uint8_t _page[198] {};
    uint16_t _used = 0;
    uint32_t _read_ms = 0;
    bool _pending = false;
    bool _valid_config = false;
    float _limit_a = 0;
    float _limit_rpm = 0;
    void read_fragment(uint32_t id, const uint8_t *d, uint8_t n, uint32_t stamp);
    void handle_frame(const AP_HAL::CANFrame &frame, uint32_t timestamp_ms);
};
#endif
