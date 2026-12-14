
#pragma once

#include <cstdint>


// ==========================================
// キャリブレーション監視結果
// ==========================================

enum class CalibrationResult {

    NOT_STARTED,

    WAITING,

    RUNNING,

    SUCCESS,

    AXIS_ERROR,

    HEARTBEAT_TIMEOUT,

    START_TIMEOUT,

    TOTAL_TIMEOUT,

    PROCEDURE_FAILED,

    UNEXPECTED_STATE

};


// ==========================================
// キャリブレーション監視クラス
//
// Heartbeat情報のみを用いて、
// キャリブレーションの進行状態を判定する。
//
// このクラスはモータへの指令を送信しない。
// ==========================================

class CalibrationMonitor {

private:

    // ODriveの軸状態
    static constexpr uint8_t STATE_IDLE = 1;

    // ODriveの正常終了コード
    static constexpr uint8_t RESULT_SUCCESS = 0;

    // キャリブレーション開始待機時間 [ms]
    static constexpr long long START_TIMEOUT_MS = 3000;

    // キャリブレーション全体の制限時間 [ms]
    static constexpr long long TOTAL_TIMEOUT_MS = 60000;

    // Heartbeatの許容経過時間 [ms]
    static constexpr long long HEARTBEAT_TIMEOUT_MS = 500;


    // 監視開始時刻
    long long start_ms_ = 0;

    // 最後に処理したHeartbeatの時刻
    long long last_stamp_ms_ = 0;

    // キャリブレーション状態を確認したか
    bool calibration_seen_ = false;

    // 現在の監視結果
    CalibrationResult result_ =
        CalibrationResult::NOT_STARTED;


    // ======================================
    // キャリブレーション関連状態の確認
    // ======================================

    static bool is_calibration_state(
        uint8_t state
    ) {

        switch (state) {

            case 3:  // FULL_CALIBRATION_SEQUENCE

            case 4:  // MOTOR_CALIBRATION

            case 6:  // ENCODER_INDEX_SEARCH

            case 7:  // ENCODER_OFFSET_CALIBRATION

            case 10: // ENCODER_DIR_FIND

            case 12: // ENCODER_HALL_POLARITY_CALIBRATION

            case 13: // ENCODER_HALL_PHASE_CALIBRATION

                return true;

            default:

                return false;
        }
    }


    // ======================================
    // 監視終了状態の確認
    // ======================================

    bool is_finished() const {

        return

            result_ != CalibrationResult::NOT_STARTED &&

            result_ != CalibrationResult::WAITING &&

            result_ != CalibrationResult::RUNNING;
    }


public:

    // ======================================
    // 監視開始
    // ======================================

    void start(long long now_ms) {

        start_ms_ = now_ms;

        last_stamp_ms_ = 0;

        calibration_seen_ = false;

        result_ = CalibrationResult::WAITING;
    }


    // ======================================
    // Heartbeat情報による状態更新
    // ======================================

    CalibrationResult update(

        bool heartbeat_valid,

        uint32_t axis_error,

        uint8_t axis_state,

        uint8_t procedure_result,

        long long heartbeat_stamp_ms,

        long long now_ms

    ) {

        // 未開始または監視終了済みの場合
        if (

            result_ == CalibrationResult::NOT_STARTED ||

            is_finished()

        ) {

            return result_;
        }


        // 全体の制限時間を確認する
        if (

            now_ms - start_ms_ >= TOTAL_TIMEOUT_MS

        ) {

            result_ = CalibrationResult::TOTAL_TIMEOUT;

            return result_;
        }


        // Heartbeat受信状態を確認する
        if (

            !heartbeat_valid ||

            heartbeat_stamp_ms <= 0 ||

            heartbeat_stamp_ms > now_ms ||

            now_ms - heartbeat_stamp_ms
                > HEARTBEAT_TIMEOUT_MS

        ) {

            result_ =
                CalibrationResult::HEARTBEAT_TIMEOUT;

            return result_;
        }


        // ODriveのエラー状態を確認する
        if (axis_error != 0) {

            result_ = CalibrationResult::AXIS_ERROR;

            return result_;
        }


        // キャリブレーション開始の制限時間
        if (

            !calibration_seen_ &&

            now_ms - start_ms_ >= START_TIMEOUT_MS

        ) {

            result_ = CalibrationResult::START_TIMEOUT;

            return result_;
        }


        // 開始前のHeartbeatは判定に使用しない
        if (heartbeat_stamp_ms <= start_ms_) {

            return result_;
        }


        // 同じHeartbeatを繰り返し処理しない
        if (heartbeat_stamp_ms <= last_stamp_ms_) {

            return result_;
        }

        last_stamp_ms_ = heartbeat_stamp_ms;


        // ==================================
        // キャリブレーション実行状態
        // ==================================

        if (is_calibration_state(axis_state)) {

            calibration_seen_ = true;

            result_ = CalibrationResult::RUNNING;

            return result_;
        }


        // ==================================
        // IDLE状態の確認
        // ==================================

        if (axis_state == STATE_IDLE) {

            // キャリブレーション開始前のIDLEは
            // 成功として判定しない。
            if (!calibration_seen_) {

                return result_;
            }


            // キャリブレーション実行後に
            // 正常終了コードを確認する。
            if (procedure_result == RESULT_SUCCESS) {

                result_ = CalibrationResult::SUCCESS;

            } else {

                result_ =
                    CalibrationResult::PROCEDURE_FAILED;
            }

            return result_;
        }


        // 想定外の軸状態への遷移
        result_ = CalibrationResult::UNEXPECTED_STATE;

        return result_;
    }


    // ======================================
    // 現在の監視結果を取得する
    // ======================================

    CalibrationResult result() const {

        return result_;
    }


    // ======================================
    // キャリブレーション成功判定
    // ======================================

    bool succeeded() const {

        return result_ == CalibrationResult::SUCCESS;
    }


    // ======================================
    // キャリブレーション失敗判定
    // ======================================

    bool failed() const {

        return is_finished() && !succeeded();
    }
};
