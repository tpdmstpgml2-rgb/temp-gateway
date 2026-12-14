
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>

#include "thread_safe_store.h"
#include "thread_safe_vector.h"


// ==========================================
// Raspberry Pi PicoおよびADCの設定
// ==========================================

constexpr int NUM_PICO = 6;      // Picoの台数
constexpr int ADC_PER_PICO = 3;  // Pico1台あたりのADC数


// ==========================================
// スレッド間で共有するデータ格納領域
// ==========================================

inline ThreadSafeStore g_thread_safe_store;


// ポテンショメータのADC取得値を格納
inline ThreadSafeVector<
    std::array<
        std::array<uint16_t, ADC_PER_PICO>,
        NUM_PICO
    >
> g_pot_values(1);


// ==========================================
// ポテンショメータデータの受信時刻
//
// 各Picoの最終受信時刻をミリ秒単位で保持する。
// センサデータの更新状態の確認に使用する。
// ==========================================

inline std::array<
    std::atomic<long long>,
    NUM_PICO
> g_pot_stamp{};


// ==========================================
// 単調増加クロックによる時刻取得
//
// 戻り値：時刻 [ms]
// システム時刻の変更による影響を受けない。
// ==========================================

inline long long monotonic_ms() {
    return std::chrono::duration_cast<
        std::chrono::milliseconds
    >(
        std::chrono::steady_clock::now()
            .time_since_epoch()
    ).count();
}
