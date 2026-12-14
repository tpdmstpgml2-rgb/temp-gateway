
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <cmath>

#include "thread_safe_store.h"
#include "thread_safe_vector.h"


// ==========================================
// Raspberry Pi PicoおよびADCの設定
// ==========================================

constexpr int NUM_PICO = 6;
constexpr int ADC_PER_PICO = 3;


// ==========================================
// ODriveの制御軸数
// ==========================================

constexpr int NUM_ODRIVE_AXES = 16;


// ==========================================
// スレッド間で共有するデータ格納領域
// ==========================================

inline ThreadSafeStore g_thread_safe_store;


// ポテンショメータのADC取得値を格納する
inline ThreadSafeVector<
    std::array<
        std::array<uint16_t, ADC_PER_PICO>,
        NUM_PICO
    >
> g_pot_values(1);


// ==========================================
// ポテンショメータデータの最終受信時刻
// ==========================================

inline std::array<
    std::atomic<long long>,
    NUM_PICO
> g_pot_stamp{};


// ==========================================
// 単調増加クロックによる時刻取得
//
// 戻り値：時刻 [ms]
// ==========================================

inline long long monotonic_ms() {

    return std::chrono::duration_cast<
        std::chrono::milliseconds
    >(
        std::chrono::steady_clock::now()
            .time_since_epoch()
    ).count();
}


// ==========================================
// ODriveエンコーダフィードバックデータ
//
// pos      : 現在位置 [turn]
// vel      : 現在速度 [turn/s]
// stamp_ms : 最終受信時刻 [ms]
// valid    : データの有効状態
// ==========================================

struct EncoderFeedback {

    float pos = 0.0f;
    float vel = 0.0f;

    long long stamp_ms = 0;

    bool valid = false;
};


// ==========================================
// エンコーダデータの共有領域
//
// 配列番号：0 ～ 15
// CANノードID：1 ～ 16
// ==========================================

// スレッド間の同時アクセスを防止する
inline std::mutex g_encoder_mutex;


// 各モータの最新エンコーダ情報
inline std::array<
    EncoderFeedback,
    NUM_ODRIVE_AXES
> g_encoder_feedback{};


// ==========================================
// エンコーダフィードバックの更新
// ==========================================

inline void update_encoder_feedback(
    int node_id,
    float pos,
    float vel
) {

    // CANノードIDの範囲確認
    if (
        node_id < 1 ||
        node_id > NUM_ODRIVE_AXES
    ) {
        return;
    }

    // NaNおよび無限大のデータを除外する
    if (
        !std::isfinite(pos) ||
        !std::isfinite(vel)
    ) {
        return;
    }

    // 共有データへの排他アクセス
    std::lock_guard<std::mutex> lock(
        g_encoder_mutex
    );

    // 最新データを保存する
    g_encoder_feedback[node_id - 1] = {

        pos,
        vel,
        monotonic_ms(),
        true
    };
}


// ==========================================
// 最新エンコーダデータの取得
//
// node_id    : CANノードID
// out        : 取得したデータの格納先
// max_age_ms : 許容データ経過時間 [ms]
//
// true  : 有効なデータの取得成功
// false : 未受信、通信途絶、無効データ
// ==========================================

inline bool get_encoder_feedback(
    int node_id,
    EncoderFeedback& out,
    long long max_age_ms = 100
) {

    // 引数の有効範囲を確認する
    if (
        node_id < 1 ||
        node_id > NUM_ODRIVE_AXES ||
        max_age_ms <= 0
    ) {
        return false;
    }

    // 共有データへの排他アクセス
    std::lock_guard<std::mutex> lock(
        g_encoder_mutex
    );

    const auto& sample =
        g_encoder_feedback[node_id - 1];

    // 最終受信時刻からの経過時間を計算する
    const auto age =
        monotonic_ms() - sample.stamp_ms;

    // 未受信または古いデータは使用しない
    if (
        !sample.valid ||
        age < 0 ||
        age > max_age_ms
    ) {
        return false;
    }

    // 有効なエンコーダデータを取得する
    out = sample;

    return true;
}


// ==========================================
// 全エンコーダデータの無効化
//
// CAN通信異常時や受信スレッド終了時に使用する
// ==========================================

inline void invalidate_encoder_feedback() {

    std::lock_guard<std::mutex> lock(
        g_encoder_mutex
    );

    for (auto& sample : g_encoder_feedback) {

        sample.valid = false;
    }
}
