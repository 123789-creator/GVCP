#pragma once

#include <AP_HAL/AP_HAL.h>
#include "BenchSpeed.h"
// This branch builds a dedicated OFF test. Only host regression tests opt out.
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
    bool queue_green_off();
    uint32_t tx_done = 0, rx_frames = 0, queued = 0, failed = 0;
    uint32_t *shared_seq = nullptr;
    bool log_ready() const;
    uint8_t monitor_port = 0;
    struct Feedback {
        uint32_t stamp[3] {};
        uint8_t seen = 0, state = 0, level = 0, life = 0, code = 0, count = 0;
        int32_t rpm = 0, nm = 0, amps = 0;
        uint16_t volts = 0;
        uint32_t change_ms = 0;
        bool advanced = false;
        uint8_t fresh_mask(uint32_t now) const {
            uint8_t bits = 0;
            for (uint8_t i = 0; i < 3; ++i) {
                if ((seen & (1U << i)) && now - stamp[i] <= (i == 2 ? 300U : 50U)) {
                    bits |= 1U << i;
                }
            }
            return bits;
        }
        bool live(uint32_t now) const {
            return (fresh_mask(now) & 1U) && advanced && now - change_ms <= 50U;
        }
        bool ready_for_off(uint32_t now) const {
            return seen == 7 && advanced && now - change_ms <= 50U &&
                   now - stamp[0] <= 50U && now - stamp[1] <= 50U && now - stamp[2] <= 300U;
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
