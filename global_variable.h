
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

// ==========================================
// ODrive Heartbeatデータ
//
// axis_error       : 軸のエラーコード
// axis_state       : 現在の軸状態
// procedure_result : 処理結果
// trajectory_done  : 軌道完了フラグ
// stamp_ms         : 最終受信時刻 [ms]
// valid            : データの有効状態
// ==========================================

struct ODriveHeartbeat {

    uint32_t axis_error = 0;

    uint8_t axis_state = 0;
    uint8_t procedure_result = 0;
    uint8_t trajectory_done = 0;

    long long stamp_ms = 0;

    bool valid = false;
};


// ==========================================
// Heartbeatデータの共有領域
// ==========================================

inline std::mutex g_heartbeat_mutex;

inline std::array<
    ODriveHeartbeat,
    NUM_ODRIVE_AXES
> g_odrive_heartbeat{};


// ==========================================
// Heartbeatデータの更新
// ==========================================

inline void update_odrive_heartbeat(
    int node_id,
    uint32_t axis_error,
    uint8_t axis_state,
    uint8_t procedure_result,
    uint8_t trajectory_done
) {

    // CANノードIDの範囲確認
    if (
        node_id < 1 ||
        node_id > NUM_ODRIVE_AXES
    ) {
        return;
    }

    // 共有データへの排他アクセス
    std::lock_guard<std::mutex> lock(
        g_heartbeat_mutex
    );

    // 最新のHeartbeat情報を保存する
    g_odrive_heartbeat[node_id - 1] = {

        axis_error,
        axis_state,
        procedure_result,
        trajectory_done,
        monotonic_ms(),
        true
    };
}


// ==========================================
// 最新Heartbeatデータの取得
//
// 未受信または指定時間以上更新されていない
// 場合はfalseを返す。
// ==========================================

inline bool get_odrive_heartbeat(
    int node_id,
    ODriveHeartbeat& out,
    long long max_age_ms = 500
) {

    if (
        node_id < 1 ||
        node_id > NUM_ODRIVE_AXES ||
        max_age_ms <= 0
    ) {
        return false;
    }

    std::lock_guard<std::mutex> lock(
        g_heartbeat_mutex
    );

    const auto& data =
        g_odrive_heartbeat[node_id - 1];

    const long long age =
        monotonic_ms() - data.stamp_ms;

    // データの有効性および受信時刻を確認する
    if (
        !data.valid ||
        age < 0 ||
        age > max_age_ms
    ) {
        return false;
    }

    out = data;

    return true;
}


// ==========================================
// 全Heartbeatデータの無効化
// ==========================================

inline void invalidate_odrive_heartbeat() {

    std::lock_guard<std::mutex> lock(
        g_heartbeat_mutex
    );

    for (auto& data : g_odrive_heartbeat) {

        data.valid = false;
    }
}
