#pragma once
#include <stdint.h>

struct AxisPins {
    uint8_t dir, pwm, brake, cs, miso;
};

// v1.4: M1/E1 ... M4/E4. Only SCK and MOSI are shared.
constexpr AxisPins axes[] = {
    {5, 6, 7, 4, 17},
    {11, 12, 13, 9, 18},
    {2, 42, 41, 1, 8},
    {48, 47, 21, 38, 10},
};
constexpr uint8_t axisCount = sizeof(axes) / sizeof(axes[0]);
