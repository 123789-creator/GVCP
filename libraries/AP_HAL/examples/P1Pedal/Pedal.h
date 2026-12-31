#pragma once
#include <stdint.h>

// 单油门，前后轴使用同一条指令。无位置、姿态、遥控器或解锁状态输入。
struct Pedal {
    int direction = 0;
    int idle_ms = 0;
    int previous = 0;
    int older = 0;
    int reference = 0; // RPM x 1000

    int zero()
    {
        previous = 0;
        older = 0;
        reference = 0;
        return 0;
    }

    int reset()
    {
        direction = 0;
        idle_ms = 0;
        return zero();
    }

    // 单位 mV、ms。gear 为 0 空挡，1 前进，-1 倒挡，2 冲突。
    int update(int mv, int gear, int dt, bool healthy, bool stopped)
    {
        if (!healthy || dt <= 0 || dt > 50 || mv < 650 || mv >= 4300 ||
            gear < -1 || gear > 1) {
            return reset();
        }
        if (direction != 0 && gear != direction) {
            reset();
        }
        // 上电、换向或通信中断后，只在松油门且静止时接受方向。
        // 空挡允许提前累计松油门时间。正常回油保留当前方向。
        if (direction == 0) {
            if (mv > 900 || !stopped) {
                return reset();
            }
            if (idle_ms < 300) {
                idle_ms += dt;
            }
            if (idle_ms >= 300) {
                direction = gear;
            }
            return zero();
        }
        if (mv <= 900) {
            return zero();
        }
        // 三点中值去毛刺。由 900~4170 mV 线性映射到 0~5000 RPM。
        const int low = previous < older ? previous : older;
        const int high = previous > older ? previous : older;
        const int mid = mv < low ? low : (mv > high ? high : mv);
        older = previous;
        previous = mv;
        const int input = mid > 4170 ? 4170 : mid;
        const int target = input <= 900 ? 0 : ((input - 900) * 5000 + 1635) / 3270;
        // 沿用 P1 的 750 RPM/s 上升斜率。回油不限制下降速度。
        const int next = reference + 750 * dt;
        reference = next < target * 1000 ? next : target * 1000;
        return reference < 100000 ? 0 : direction * ((reference + 500) / 1000);
    }
};

inline void pack_k2(int rpm, uint8_t seq, uint8_t *data)
{
    const int speed = 32000 + rpm;
    data[0] = 0;
    data[1] = 125;
    data[2] = speed & 255;
    data[3] = speed >> 8;
    data[4] = rpm == 0 ? 0 : 3;
    data[5] = 0;
    data[6] = 0;
    data[7] = seq;
}
