
#pragma once

// Global constants
#include <array>

// Potentiometer calibration values
constexpr std::array<int, 16> POT_DEFAULT_ANGLES = {
    2076, 1962, 726,   // leg1
    1780, 1409, 3232,  // leg2
    1891, 1979, 2215,  // leg3
    3223, 1982, 2035,  // leg4
    2048, 2048,       // body1
    2048, 2048        // body2
};


// ==========================================
// Motor enable settings
// true  = ON
// false = OFF
// ==========================================

constexpr bool ENABLE_LEG1 = true;
constexpr bool ENABLE_LEG2 = false;
constexpr bool ENABLE_LEG3 = false;
constexpr bool ENABLE_LEG4 = false;


// ==========================================
// Internal motor enable mask
// Do not edit below
// ==========================================

constexpr unsigned TEST_LEG_MASK =
    (ENABLE_LEG1 ? 0x01u : 0u) |
    (ENABLE_LEG2 ? 0x02u : 0u) |
    (ENABLE_LEG3 ? 0x04u : 0u) |
    (ENABLE_LEG4 ? 0x08u : 0u);

constexpr bool test_axis_enabled(int node) {
    return node >= 1 &&
           node <= 12 &&
           (TEST_LEG_MASK & (1u << ((node - 1) / 3)));
}


