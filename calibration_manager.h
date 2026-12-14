
#pragma once

#include <array>
#include <cstdint>

#include "constants.h"
#include "global_variable.h"
#include "calibration_monitor.h"


// ==========================================
// 全駆動軸のキャリブレーション状態
// ==========================================

enum class CalibrationGroupState {

    NOT_STARTED,
    RUNNING,
    SUCCESS,
    FAILED

};


// ==========================================
// 複数軸のキャリブレーション監視クラス
//
// 有効な駆動軸のみ監視する。
// 全ての有効軸が成功した場合のみ、
// グループ全体を成功と判定する。
//
// このクラスはCAN指令を送信しない。
// ==========================================

class CalibrationManager {

private:

    static constexpr long long HEARTBEAT_TIMEOUT_MS = 500;

    std::array<
        CalibrationMonitor,
        NUM_ODRIVE_AXES
    > monitors_{};

    std::array<
        bool,
        NUM_ODRIVE_AXES
    > enabled_{};

    CalibrationGroupState state_ =
        CalibrationGroupState::NOT_STARTED;

    int failed_node_ = 0;


public:

    // ======================================
    // キャリブレーション監視開始
    // ======================================

    bool start() {

        enabled_.fill(false);

        failed_node_ = 0;

        state_ = CalibrationGroupState::NOT_STARTED;

        int enabled_count = 0;


        // 有効な全駆動軸の事前確認
        for (int i = 0; i < NUM_ODRIVE_AXES; ++i) {

            const int id = i + 1;

            if (!test_axis_enabled(id)) {
                continue;
            }

            ODriveHeartbeat heartbeat{};


            // Heartbeatの受信状態を確認する
            if (
                !get_odrive_heartbeat(
                    id,
                    heartbeat,
                    HEARTBEAT_TIMEOUT_MS
                )
            ) {

                failed_node_ = id;

                state_ = CalibrationGroupState::FAILED;

                return false;
            }


            // エラーが存在する場合は開始しない
            if (heartbeat.axis_error != 0) {

                failed_node_ = id;

                state_ = CalibrationGroupState::FAILED;

                return false;
            }


            // IDLE状態であることを確認する
            if (heartbeat.axis_state != 1) {

                failed_node_ = id;

                state_ = CalibrationGroupState::FAILED;

                return false;
            }

            enabled_[i] = true;

            ++enabled_count;
        }


        // 有効な駆動軸が存在しない場合
        if (enabled_count == 0) {

            state_ = CalibrationGroupState::FAILED;

            return false;
        }


        // 全駆動軸の監視開始時刻を統一する
        const long long now_ms = monotonic_ms();

        for (int i = 0; i < NUM_ODRIVE_AXES; ++i) {

            if (enabled_[i]) {

                monitors_[i].start(now_ms);
            }
        }

        state_ = CalibrationGroupState::RUNNING;

        return true;
    }


    // ======================================
    // 全駆動軸の監視状態更新
    // ======================================

    CalibrationGroupState update() {

        if (
            state_ != CalibrationGroupState::RUNNING
        ) {

            return state_;
        }

        bool all_success = true;


        for (int i = 0; i < NUM_ODRIVE_AXES; ++i) {

            if (!enabled_[i]) {
                continue;
            }

            const int id = i + 1;

            ODriveHeartbeat heartbeat{};


            // 最新Heartbeatを取得する
            const bool heartbeat_valid =
                get_odrive_heartbeat(
                    id,
                    heartbeat,
                    HEARTBEAT_TIMEOUT_MS
                );


            // 成功済みの軸についても
            // 通信状態およびエラーを確認する
            if (
                !heartbeat_valid ||
                heartbeat.axis_error != 0
            ) {

                failed_node_ = id;

                state_ = CalibrationGroupState::FAILED;

                return state_;
            }


            // 成功済みの軸がIDLE状態を維持しているか確認
            if (
                monitors_[i].succeeded() &&
                (
                    heartbeat.axis_state != 1 ||
                    heartbeat.procedure_result != 0
                )
            ) {

                failed_node_ = id;

                state_ = CalibrationGroupState::FAILED;

                return state_;
            }


            // 各軸のキャリブレーション状態を更新する
            monitors_[i].update(

                heartbeat_valid,

                heartbeat.axis_error,

                heartbeat.axis_state,

                heartbeat.procedure_result,

                heartbeat.stamp_ms,

                monotonic_ms()

            );


            // 1軸でも失敗した場合は
            // グループ全体を失敗と判定する
            if (monitors_[i].failed()) {

                failed_node_ = id;

                state_ = CalibrationGroupState::FAILED;

                return state_;
            }


            // 全軸の成功状態を確認する
            if (!monitors_[i].succeeded()) {

                all_success = false;
            }
        }


        // 全有効軸が成功した場合
        if (all_success) {

            state_ = CalibrationGroupState::SUCCESS;
        }

        return state_;
    }


    // ======================================
    // グループ全体の監視状態取得
    // ======================================

    CalibrationGroupState state() const {

        return state_;
    }


    // ======================================
    // 指定軸のキャリブレーション結果取得
    // ======================================

    CalibrationResult axis_result(int node_id) const {

        if (
            node_id < 1 ||
            node_id > NUM_ODRIVE_AXES
        ) {

            return CalibrationResult::NOT_STARTED;
        }

        if (!enabled_[node_id - 1]) {

            return CalibrationResult::NOT_STARTED;
        }

        return monitors_[node_id - 1].result();
    }


    // ======================================
    // 異常が発生したCANノードIDの取得
    // ======================================

    int failed_node() const {

        return failed_node_;
    }


    // ======================================
    // 監視対象軸の確認
    // ======================================

    bool axis_enabled(int node_id) const {

        if (
            node_id < 1 ||
            node_id > NUM_ODRIVE_AXES
        ) {

            return false;
        }

        return enabled_[node_id - 1];
    }


    // ======================================
    // 監視状態のリセット
    // ======================================

    void reset() {

        enabled_.fill(false);

        monitors_.fill(CalibrationMonitor{});

        failed_node_ = 0;

        state_ = CalibrationGroupState::NOT_STARTED;
    }
};
