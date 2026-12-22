#pragma once
#include <stdint.h>

// Final mode-2 gate. Units: milliseconds, deciamps on CAN, milliamps internally.
class PedalStart {
public:
    enum class Phase : uint8_t { WAIT_RELEASE, ARMED_ZERO, ZERO_HOLD, SOFT_START, RUNNING_IQ, FAULT_HOLD };
    enum class Reason : uint8_t { NO_ERROR_SS, BAD_INPUT, CAN_STATUS, REVERSE_MOTION, SEND_FAILED, NO_MOTION, DEADLINE };
    Phase phase = Phase::WAIT_RELEASE;
    Reason last_fault = Reason::NO_ERROR_SS;

    void reset() {
        if (phase != Phase::FAULT_HOLD) { phase = Phase::WAIT_RELEASE; }
        timing = false;
        current_ma = 0;
        waiting_motion = false;
        motion_seen = false;
    }

    void fault(uint32_t now, Reason why) {
        reset();
        phase = Phase::FAULT_HOLD;
        stamp = now;
        last_fault = why;
    }

    bool ready() const {
        return phase != Phase::WAIT_RELEASE && phase != Phase::FAULT_HOLD;
    }

    int16_t step(uint32_t now, uint32_t elapsed, float pedal, int16_t goal_da,
                 uint16_t rate, bool stationary, bool moving) {
        if (phase == Phase::FAULT_HOLD) {
            if (now - stamp < 800U) { return 0; }
            phase = Phase::WAIT_RELEASE;
        }
        if (pedal < 0.05f) {
            if (phase != Phase::WAIT_RELEASE && phase != Phase::ARMED_ZERO) { reset(); }
            if (!stationary) { reset(); return 0; }
            if (!timing) { stamp = now; timing = true; }
            if (now - stamp >= 300U) { phase = Phase::ARMED_ZERO; }
            return 0;
        }
        if (phase == Phase::WAIT_RELEASE) { reset(); return 0; }
        if (phase == Phase::ARMED_ZERO) {
            if (!stationary) { reset(); return 0; }
            if (goal_da == 0) { return 0; }
            stamp = now;
            phase = Phase::ZERO_HOLD;
            return 0;
        }
        if (goal_da == 0) { reset(); return 0; }
        if (phase == Phase::ZERO_HOLD) {
            if (!stationary) { reset(); return 0; }
            if (now - stamp < 300U) { return 0; }
            phase = Phase::SOFT_START;
            return 0;
        }

        // A delayed cycle never causes a catch-up jump. Withdrawal is immediate.
        const uint32_t goal_ma = uint32_t(goal_da > 0 ? goal_da : -goal_da) * 100U;
        current_ma += rate * (elapsed > 10U ? 10U : elapsed);
        if (current_ma >= goal_ma) {
            current_ma = goal_ma;
            phase = Phase::RUNNING_IQ;
        } else {
            phase = Phase::SOFT_START;
        }
        const int16_t da = int16_t(current_ma / 100U);
        if (da != 0 && !moving) {
            if (!waiting_motion) { waiting_motion = true; stamp = now; }
            if (now - stamp >= (motion_seen ? 1500U : 2000U)) { fault(now, Reason::NO_MOTION); return 0; }
        } else {
            waiting_motion = false;
            if (da != 0 && moving) { motion_seen = true; }
        }
        return goal_da > 0 ? da : -da;
    }
private:
    uint32_t stamp = 0;
    uint32_t current_ma = 0;
    bool timing = false;
    bool waiting_motion = false;
    bool motion_seen = false;
};
