
#pragma once

#include <array>

// ==========================================
// ポテンショメータの原点基準値
// ==========================================

constexpr std::array<int, 16> POT_DEFAULT_ANGLES = {
    2076, 1962, 726,   // 脚1
    1780, 1409, 3232,  // 脚2
    1891, 1979, 2215,  // 脚3
    3223, 1982, 2035,  // 脚4
    2048, 2048,       // 胴体1
    2048, 2048        // 胴体2
};


// ==========================================
// 各脚の駆動有効・無効設定
// true  : 駆動有効
// false : 駆動無効
// ==========================================

constexpr bool ENABLE_LEG1 = true;   // 脚1
constexpr bool ENABLE_LEG2 = false;  // 脚2
constexpr bool ENABLE_LEG3 = false;  // 脚3
constexpr bool ENABLE_LEG4 = false;  // 脚4


// ==========================================
// 駆動対象脚のビットマスク生成
// 以下の設定は原則として変更不要
// ==========================================

constexpr unsigned TEST_LEG_MASK =
    (ENABLE_LEG1 ? 0x01u : 0u) |
    (ENABLE_LEG2 ? 0x02u : 0u) |
    (ENABLE_LEG3 ? 0x04u : 0u) |
    (ENABLE_LEG4 ? 0x08u : 0u);


// ==========================================
// CANノードIDに基づく駆動対象判定
//
// 脚1：Node ID 1 ～ 3
// 脚2：Node ID 4 ～ 6
// 脚3：Node ID 7 ～ 9
// 脚4：Node ID 10 ～ 12
// 胴体：Node ID 13 ～ 16（常に無効）
// ==========================================

constexpr bool test_axis_enabled(int node) {
    return node >= 1 &&
           node <= 12 &&
           (TEST_LEG_MASK & (1u << ((node - 1) / 3)));
}
