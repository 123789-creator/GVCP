#pragma once
#include <AP_Math/AP_Math.h>
#include <stdint.h>

// Outer speed loop, expressed in K2 feedback units. No reverse torque.
// The caller validates configuration, gear, sign and feedback freshness.
class GVSpeedPI {
public:
    void reset() { *this = GVSpeedPI{}; }
    float reference() const { return ref; }
    float integral() const { return sum; }

    int16_t step(float demand, float measured, float limit, uint32_t dt_ms,
                 uint32_t sample_ms, float accel, float kp, float ki, float rise)
    {
        if (demand <= 0 || dt_ms > 50U) {
            reset();
            return 0;
        }
        const float dt = dt_ms * 0.001f;
        const bool falling = demand < ref;
        const float next = ref + accel * dt;
        ref = demand < next ? demand : next;
        const float error = ref - measured;
        const float p = kp * error;
        // Close the loop only on new paired samples. Reject windup at both
        // the current ceiling and the time-dependent current rise ceiling.
        const float scale = constrain_float(error / 300.0f, 0.0f, 1.0f);
        const float allowed = amps + rise * (0.5f + 0.5f * scale) * dt;
        const float ceiling = constrain_float(falling ? amps : allowed, 0.0f, limit);
        if (falling && p + sum > ceiling) {
            sum = constrain_float(ceiling - p, 0.0f, sum);
        }
        if (sample_ms != 0 && !falling) {
            const float inc = ki * error * (sample_ms * 0.001f);
            if (inc < 0 || p + sum < ceiling) {
                const float bound = inc > 0 ? ceiling - p : limit;
                sum = constrain_float(sum + inc, 0.0f, bound);
            }
        }
        if (measured > ref + 10.0f) {
            sum = 0;
            amps = 0;
        } else {
            amps = constrain_float(p + sum, 0.0f, ceiling);
        }
        return int16_t(amps * 10.0f);
    }

private:
    float ref = 0;
    float sum = 0;
    float amps = 0;
};
