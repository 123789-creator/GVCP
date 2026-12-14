#include "AP_MX_CAN.h"

#if HAL_CANMANAGER_ENABLED && HAL_MAX_CAN_PROTOCOL_DRIVERS
#include <AP_Math/AP_Math.h>

static constexpr uint8_t first_node = 0xEF;
static constexpr uint32_t status_timeout_ms = 200;

static uint16_t get_le16(const uint8_t *data)
{
    return uint16_t(data[0]) | (uint16_t(data[1]) << 8);
}

bool AP_MX_CAN::add_interface(AP_HAL::CANIface *can_iface)
{
    // V1 uses a single dedicated CAN interface.
    if (_can_iface != nullptr || can_iface == nullptr || !can_iface->is_initialized()) {
        return false;
    }
    _can_iface = can_iface;
    return true;
}

void AP_MX_CAN::init(uint8_t, bool)
{
    // Serviced by the Rover scheduler, not a separate thread.
}

void AP_MX_CAN::update()
{
    if (_can_iface == nullptr) {
        return;
    }
    // Bound work per invocation, including unrelated CAN traffic.
    for (uint8_t i = 0; i < 32; i++) {
        AP_HAL::CANFrame frame;
        uint64_t timestamp_us;
        AP_HAL::CANIface::CanIOFlags flags;
        if (_can_iface->receive(frame, timestamp_us, flags) != 1) {
            break;
        }
        const uint64_t now = AP_HAL::micros64();
        if (timestamp_us > now || now - timestamp_us > status_timeout_ms * 1000ULL) {
            continue;
        }
        handle_frame(frame, uint32_t(timestamp_us / 1000U));
    }
}

void AP_MX_CAN::handle_frame(const AP_HAL::CANFrame &frame, uint32_t timestamp_ms)
{
    if (!frame.isExtended() || frame.isRemoteTransmissionRequest() ||
        frame.isErrorFrame() || frame.isCanFDFrame() || frame.dlc != 8) {
        return;
    }
    const uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;
    const uint8_t node = id & 0xFF;
    if (node != first_node && node != first_node + 1) {
        return;
    }
    Motor &m = _motor[node - first_node];

    switch (id & 0x1FFFFF00U) {
    case 0x1801D000U:
        m.voltage = get_le16(frame.data) * 0.1f;
        m.current = (int32_t(get_le16(&frame.data[4])) - 32000) * 0.1f;
        m.rpm = int32_t(get_le16(&frame.data[6])) - 32000;
        m.status1_ms = timestamp_ms;
        m.status1_received = true;
        break;
    case 0x1802D000U:
        m.faults = uint32_t(frame.data[3]) |
                   (uint32_t(frame.data[4]) << 8) |
                   (uint32_t(frame.data[5]) << 16);
        m.status2_ms = timestamp_ms;
        m.status2_received = true;
        break;
    }
}

bool AP_MX_CAN::healthy() const
{
    if (_can_iface == nullptr || !_can_iface->is_initialized() || _can_iface->is_busoff()) {
        return false;
    }
    const uint32_t now = AP_HAL::millis();
    for (const Motor &m : _motor) {
        if (!m.status1_received || !m.status2_received ||
            now - m.status1_ms > status_timeout_ms ||
            now - m.status2_ms > status_timeout_ms || m.faults != 0) {
            return false;
        }
    }
    return true;
}

bool AP_MX_CAN::stopped() const
{
    return healthy() && fabsf(_motor[0].rpm) <= 10.0f && fabsf(_motor[1].rpm) <= 10.0f;
}

bool AP_MX_CAN::send_motor_stop(uint8_t index)
{
    // Both targets are offset-encoded zero. RUN, speed mode, reset and brake clear.
    const uint8_t data[8] {0x00, 0x7D, 0x00, 0x7D, 0, 0, 0, _heartbeat};
    const uint32_t id = 0x0C0100D0U | (uint32_t(first_node + index) << 8);
    const AP_HAL::CANFrame frame(id | AP_HAL::CANFrame::FlagEFF, data, sizeof(data));
    return _can_iface->send(frame, AP_HAL::micros64() + 2000,
                            AP_HAL::CANIface::AbortOnError) == 1;
}

bool AP_MX_CAN::send_stop()
{
    if (_can_iface == nullptr) {
        return false;
    }
    const bool front = send_motor_stop(0);
    const bool rear = send_motor_stop(1);
    _heartbeat++;
    return front && rear;
}
#endif
