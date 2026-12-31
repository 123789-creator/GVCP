#include <AP_HAL/AP_HAL.h>
#include <hal.h>
#include <AP_HAL_ChibiOS/CANIface.h>
#if HAL_CANMANAGER_ENABLED
#include <AP_CANManager/AP_CANManager.h>
#endif
#include "Pedal.h"

const AP_HAL::HAL &hal = AP_HAL::get_HAL();
void setup();
void loop();

namespace {
#if HAL_CANMANAGER_ENABLED
// ChibiOS CAN 驱动的 Debug 宏会调用 AP::can()。仅建立日志对象，不启动协议栈。
AP_CANManager can_log_owner;
#endif
ChibiOS::CANIface bus(0); // CAN1
AP_HAL::AnalogSource *pedal_adc;
Pedal pedal;
bool connected;
uint32_t last_ms;
uint8_t sequence;

struct Motor {
    int rpm;
    bool fault;
    bool seen[2];
    uint32_t stamp[2];

    bool healthy(uint32_t now) const
    {
        return !fault && seen[0] && seen[1] &&
               now - stamp[0] <= 120 && now - stamp[1] <= 120;
    }
    bool stopped() const { return rpm >= -10 && rpm <= 10; }
};
Motor motors[2];

void receive_status()
{
    bool rd = true, wr = false;
    (void)bus.select(rd, wr, nullptr, AP_HAL::micros64());
    for (unsigned i = 0; i < 32; i++) {
        AP_HAL::CANFrame frame;
        uint64_t stamp;
        AP_HAL::CANIface::CanIOFlags flags;
        if (bus.receive(frame, stamp, flags) != 1) { break; }
        if (!frame.isExtended() || frame.isRemoteTransmissionRequest() ||
            frame.isErrorFrame() || frame.isCanFDFrame() || frame.dlc != 8) { continue; }
        const uint64_t now_us = AP_HAL::micros64();
        if (stamp > now_us || now_us - stamp > 120000U) { continue; }
        const uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;
        const unsigned node = id & 255U;
        if (node != 239 && node != 240) { continue; }
        const uint32_t type = id >> 8;
        if (type != 0x1801D0U && type != 0x1802D0U) { continue; }
        Motor &m = motors[node - 239];
        const unsigned page = type == 0x1801D0U ? 0 : 1;
        m.stamp[page] = uint32_t(stamp / 1000U);
        m.seen[page] = true;
        const uint8_t *d = frame.data;
        if (page == 0) {
            m.rpm = (int(d[6]) | (int(d[7]) << 8)) - 32000;
        } else {
            m.fault = (d[3] | d[4] | d[5]) != 0;
        }
    }
}

bool send_pair(int rpm)
{
    uint8_t data[8];
    pack_k2(rpm, sequence++, data);
    bool ok = true;
    for (unsigned node = 239; node <= 240; node++) {
        const uint32_t id = 0x0C0100D0U | (node << 8);
        const AP_HAL::CANFrame frame(id | AP_HAL::CANFrame::FlagEFF, data, 8);
        if (bus.send(frame, AP_HAL::micros64() + 2000U, AP_HAL::CANIface::AbortOnError) != 1) {
            ok = false;
            if (rpm != 0) { break; }
        }
    }
    return ok;
}
}

void setup()
{
    pedal_adc = hal.analogin->channel(HAL_GVCP_THR_PIN);
    hal.gpio->pinMode(HAL_GVCP_FWD_PIN, HAL_GPIO_INPUT);
    hal.gpio->pinMode(HAL_GVCP_REV_PIN, HAL_GPIO_INPUT);
    hal.gpio->write(HAL_GVCP_FWD_PIN, 0);
    hal.gpio->write(HAL_GVCP_REV_PIN, 0);
    connected = bus.init(500000U, AP_HAL::CANIface::NormalMode);
    last_ms = AP_HAL::millis();
    hal.console->printf("P1Pedal CAN1 500k 239/240 5000RPM init=%u\n", unsigned(connected));
}

void loop()
{
    hal.scheduler->delay(10);
    if (!connected) { return; }
    receive_status();
    const uint32_t now = AP_HAL::millis();
    const uint32_t elapsed = now - last_ms;
    last_ms = now;
    const bool fwd = hal.gpio->read(HAL_GVCP_FWD_PIN);
    const bool rev = hal.gpio->read(HAL_GVCP_REV_PIN);
    const int gear = fwd ? (rev ? 2 : 1) : (rev ? -1 : 0);
    const float v = pedal_adc ? pedal_adc->voltage_latest() : 0.0f;
    const int mv = v >= 0.65f && v < 4.3f ? int(v * 1000.0f + 0.5f) : 0;
    const bool ok = !bus.is_busoff() && motors[0].healthy(now) && motors[1].healthy(now);
    const int rpm = pedal.update(mv, gear, elapsed > 50 ? 0 : int(elapsed), ok,
                                 motors[0].stopped() && motors[1].stopped());
    if (!send_pair(rpm)) {
        pedal.reset();
        (void)send_pair(0);
    }
}

AP_HAL_MAIN();
