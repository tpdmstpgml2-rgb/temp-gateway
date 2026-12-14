
#include "ctrl_manager.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <thread>

#include "can_utils.h"
#include "global_variable.h"
#include "constants.h"
#include "system_state.h"
#include "calibration_manager.h"


namespace {

// ==========================================
// 実機駆動の許可設定
//
// 安全機能の検証が完了するまで、
// 実機への駆動指令を送信しない。
// ==========================================

constexpr bool ENABLE_PHYSICAL_MOTION = false;


// ==========================================
// センサデータの有効時間 [ms]
// ==========================================

constexpr long long ENCODER_TIMEOUT_MS = 100;
constexpr long long POT_TIMEOUT_MS = 500;
constexpr long long HEARTBEAT_TIMEOUT_MS = 500;


// ==========================================
// CANノードID
// ==========================================

constexpr std::array<int, 16> NODE_ID = {

    1, 2, 3,       // 脚1
    4, 5, 6,       // 脚2
    7, 8, 9,       // 脚3
    10, 11, 12,    // 脚4
    13, 14,        // 胴体1
    15, 16         // 胴体2

};


// 制御スレッド
std::thread ctrl_thread;


// 全駆動軸のキャリブレーション管理
CalibrationManager calibration_manager;


// ==========================================
// 全モータへの停止指令
// ==========================================

void stop_all_motors() {

    // GUIからの位置指令送信を停止する。
    g_thread_safe_store.Set<SystemState>(
        "system_state",
        SystemState::INIT
    );

    // キャリブレーション監視を解除する。
    calibration_manager.reset();

    // 全モータにIDLE指令を要求する。
    for (const int id : NODE_ID) {

        stop_odrive(id);
    }

    std::cout
        << "[CTRL] IDLE commands requested."
        << std::endl;
}


// ==========================================
// 有効な駆動軸の存在確認
// ==========================================

bool has_enabled_axis() {

    for (const int id : NODE_ID) {

        if (test_axis_enabled(id)) {
            return true;
        }
    }

    return false;
}


// ==========================================
// ポテンショメータ受信状態の確認
// ==========================================

bool check_pot_feedback() {

    const auto pot_values =
        g_pot_values.Back();

    for (int i = 0; i < 12; ++i) {

        if (!test_axis_enabled(i + 1)) {
            continue;
        }

        const int pico = i / 3;
        const int ch = i % 3;

        const long long stamp =
            g_pot_stamp[pico].load();

        const long long age =
            monotonic_ms() - stamp;

        // 受信時刻の確認
        if (
            stamp <= 0 ||
            age < 0 ||
            age > POT_TIMEOUT_MS
        ) {

            std::cerr
                << "[CTRL] POT timeout: Node "
                << i + 1
                << std::endl;

            return false;
        }

        // ADC値の確認
        const int adc =
            pot_values[pico][ch];

        if (adc <= 0 || adc >= 4095) {

            std::cerr
                << "[CTRL] Invalid POT: Node "
                << i + 1
                << ", ADC=" << adc
                << std::endl;

            return false;
        }
    }

    return true;
}


// ==========================================
// エンコーダ受信状態の確認
// ==========================================

bool check_encoder_feedback() {

    for (const int id : NODE_ID) {

        if (!test_axis_enabled(id)) {
            continue;
        }

        EncoderFeedback feedback{};

        if (
            !get_encoder_feedback(
                id,
                feedback,
                ENCODER_TIMEOUT_MS
            )
        ) {

            std::cerr
                << "[CTRL] Encoder timeout: Node "
                << id
                << std::endl;

            return false;
        }

        if (
            !std::isfinite(feedback.pos) ||
            !std::isfinite(feedback.vel)
        ) {

            std::cerr
                << "[CTRL] Invalid encoder: Node "
                << id
                << std::endl;

            return false;
        }
    }

    return true;
}


// ==========================================
// ODriveのHeartbeatおよびエラー確認
// ==========================================

bool check_odrive_health() {

    if (!has_enabled_axis()) {

        std::cerr
            << "[CTRL] No enabled axis."
            << std::endl;

        return false;
    }

    for (const int id : NODE_ID) {

        if (!test_axis_enabled(id)) {
            continue;
        }

        ODriveHeartbeat heartbeat{};

        if (
            !get_odrive_heartbeat(
                id,
                heartbeat,
                HEARTBEAT_TIMEOUT_MS
            )
        ) {

            std::cerr
                << "[CTRL] Heartbeat timeout: Node "
                << id
                << std::endl;

            return false;
        }

        if (heartbeat.axis_error != 0) {

            std::cerr
                << "[CTRL] Axis Error: Node "
                << id
                << " | Error=0x"
                << std::hex
                << heartbeat.axis_error
                << std::dec
                << std::endl;

            return false;
        }
    }

    return true;
}


// ==========================================
// 全センサの事前確認
// ==========================================

bool check_all_feedback() {

    return

        has_enabled_axis() &&

        check_odrive_health() &&

        check_pot_feedback() &&

        check_encoder_feedback();
}


// ==========================================
// Axis Stateの文字列変換
// ==========================================

const char* axis_state_name(uint8_t state) {

    switch (state) {

        case 0:
            return "UNDEFINED";

        case 1:
            return "IDLE";

        case 3:
            return "FULL_CALIBRATION_SEQUENCE";

        case 4:
            return "MOTOR_CALIBRATION";

        case 6:
            return "ENCODER_INDEX_SEARCH";

        case 7:
            return "ENCODER_OFFSET_CALIBRATION";

        case 8:
            return "CLOSED_LOOP_CONTROL";

        default:
            return "OTHER";
    }
}


// ==========================================
// キャリブレーション結果の文字列変換
// ==========================================

const char* calibration_result_name(
    CalibrationResult result
) {

    switch (result) {

        case CalibrationResult::NOT_STARTED:
            return "NOT_STARTED";

        case CalibrationResult::WAITING:
            return "WAITING";

        case CalibrationResult::RUNNING:
            return "RUNNING";

        case CalibrationResult::SUCCESS:
            return "SUCCESS";

        case CalibrationResult::AXIS_ERROR:
            return "AXIS_ERROR";

        case CalibrationResult::HEARTBEAT_TIMEOUT:
            return "HEARTBEAT_TIMEOUT";

        case CalibrationResult::START_TIMEOUT:
            return "START_TIMEOUT";

        case CalibrationResult::TOTAL_TIMEOUT:
            return "TOTAL_TIMEOUT";

        case CalibrationResult::PROCEDURE_FAILED:
            return "PROCEDURE_FAILED";

        case CalibrationResult::UNEXPECTED_STATE:
            return "UNEXPECTED_STATE";

        default:
            return "UNKNOWN";
    }
}


// ==========================================
// キャリブレーション監視状態の表示
// ==========================================

void display_calibration_status() {

    std::cout
        << "\n[CTRL] Calibration status"
        << std::endl;

    for (const int id : NODE_ID) {

        if (!test_axis_enabled(id)) {
            continue;
        }

        std::cout

            << "[CTRL] Node "
            << id

            << " | "

            << calibration_result_name(
                calibration_manager.axis_result(id)
            )

            << std::endl;
    }

    const int failed_node =
        calibration_manager.failed_node();

    if (failed_node != 0) {

        std::cerr

            << "[CTRL] Failed node: "

            << failed_node

            << std::endl;
    }
}


// ==========================================
// ODriveキャリブレーションの事前確認
//
// 現段階では駆動指令を送信せず、
// CalibrationManagerの開始条件のみ確認する。
// ==========================================

bool calibration_precheck() {

    std::cout

        << "[CTRL] Calibration precheck started."

        << std::endl;


    // センサおよびODrive状態の確認
    if (!check_all_feedback()) {

        std::cerr

            << "[CTRL] Feedback check failed."

            << std::endl;

        return false;
    }


    // 全有効軸のキャリブレーション開始条件確認
    if (!calibration_manager.start()) {

        std::cerr

            << "[CTRL] Calibration manager start failed."

            << std::endl;

        display_calibration_status();

        calibration_manager.reset();

        return false;
    }


    // 各軸の監視開始状態を表示する。
    display_calibration_status();


    // 実際にはキャリブレーション指令を
    // 送信していないため、監視状態を解除する。
    calibration_manager.reset();


    std::cout

        << "[CTRL] Calibration precheck passed."

        << std::endl;


    std::cout

        << "[CTRL] No calibration command sent."

        << std::endl;


    return true;
}


// ==========================================
// 原点キャリブレーションの事前確認
//
// 現在のエンコーダ位置を開始位置として
// 使用できることを確認する。
// ==========================================

bool check_zero_calibration() {

    if (!check_all_feedback()) {
        return false;
    }

    std::array<double, 16> initial_position{};

    std::array<double, 16> last_send_pos{};

    const auto pot_values =
        g_pot_values.Back();


    for (int i = 0; i < 16; ++i) {

        const int id = i + 1;

        if (!test_axis_enabled(id)) {
            continue;
        }

        EncoderFeedback feedback{};

        ODriveHeartbeat heartbeat{};


        // 現在のエンコーダ位置取得
        if (
            !get_encoder_feedback(
                id,
                feedback,
                ENCODER_TIMEOUT_MS
            )
        ) {
            return false;
        }


        // 最新Heartbeat取得
        if (
            !get_odrive_heartbeat(
                id,
                heartbeat,
                HEARTBEAT_TIMEOUT_MS
            )
        ) {
            return false;
        }

        if (heartbeat.axis_error != 0) {
            return false;
        }


        // 現在位置を原点合わせ開始位置とする。
        initial_position[i] =
            feedback.pos;

        last_send_pos[i] =
            feedback.pos;


        const int adc =
            pot_values[i / 3][i % 3];

        const int target =
            POT_DEFAULT_ANGLES[i];


        std::cout

            << "[CTRL] Node "
            << id

            << " | Initial Position="
            << initial_position[i]

            << " | POT="
            << adc

            << " | Target="
            << target

            << " | Error="
            << target - adc

            << " | Axis State="
            << axis_state_name(
                heartbeat.axis_state
            )

            << std::endl;
    }


    std::cout

        << "[CTRL] Zero calibration precheck passed."

        << std::endl;

    std::cout

        << "[CTRL] No movement performed."

        << std::endl;


    // 実際の原点合わせは行っていないため、
    // READY状態には遷移させない。

    return true;
}


// ==========================================
// ODrive状態診断
// ==========================================

void display_odrive_status() {

    std::cout

        << "\n========================================"

        << "\n[CTRL] ODrive status check"

        << "\n========================================"

        << std::endl;


    for (const int id : NODE_ID) {

        if (!test_axis_enabled(id)) {
            continue;
        }

        ODriveHeartbeat heartbeat{};

        EncoderFeedback encoder{};


        std::cout
            << "[CTRL] Node "
            << id
            << std::endl;


        if (
            get_odrive_heartbeat(
                id,
                heartbeat,
                HEARTBEAT_TIMEOUT_MS
            )
        ) {

            std::cout

                << "  Axis Error       : 0x"

                << std::hex

                << heartbeat.axis_error

                << std::dec

                << "\n  Axis State       : "

                << static_cast<int>(
                    heartbeat.axis_state
                )

                << " ("

                << axis_state_name(
                    heartbeat.axis_state
                )

                << ")"

                << "\n  Procedure Result : "

                << static_cast<int>(
                    heartbeat.procedure_result
                )

                << "\n  Trajectory Done  : "

                << static_cast<int>(
                    heartbeat.trajectory_done
                )

                << "\n  Heartbeat Age    : "

                << monotonic_ms()
                    - heartbeat.stamp_ms

                << " ms"

                << std::endl;

        } else {

            std::cout

                << "  Heartbeat        : TIMEOUT"

                << std::endl;
        }


        if (
            get_encoder_feedback(
                id,
                encoder,
                ENCODER_TIMEOUT_MS
            )
        ) {

            std::cout

                << "  Position         : "

                << encoder.pos

                << " turn"

                << "\n  Velocity         : "

                << encoder.vel

                << " turn/s"

                << "\n  Encoder Age      : "

                << monotonic_ms()
                    - encoder.stamp_ms

                << " ms"

                << std::endl;

        } else {

            std::cout

                << "  Encoder          : TIMEOUT"

                << std::endl;
        }


        std::cout

            << "----------------------------------------"

            << std::endl;
    }
}


// ==========================================
// 制御コマンド処理
// ==========================================

void ctrl_loop() {

    std::cout

        << "[CTRL] Control thread started."

        << std::endl;

    std::cout

        << "[CTRL] Physical motion enabled: "

        << ENABLE_PHYSICAL_MOTION

        << std::endl;


    // 実機駆動禁止状態で開始する。
    g_thread_safe_store.Set<SystemState>(
        "system_state",
        SystemState::INIT
    );


    while (!g_thread_safe_store.Get<bool>("fin")) {

        const int cmd =
            g_thread_safe_store.Get<int>("cmd");


        // ======================================
        // cmd=8：停止指令
        // ======================================

        if (cmd == 8) {

            stop_all_motors();
        }


        // ======================================
        // cmd=1
        // ODriveキャリブレーション事前確認
        // ======================================

        else if (cmd == 1) {

            if (!calibration_precheck()) {

                stop_all_motors();
            }
        }


        // ======================================
        // cmd=2
        // 閉ループ制御開始
        //
        // 現段階では実行禁止
        // ======================================

        else if (cmd == 2) {

            std::cerr

                << "[CTRL] Closed-loop command blocked."

                << std::endl;

            stop_all_motors();
        }


        // ======================================
        // cmd=3
        // 原点キャリブレーション事前確認
        // ======================================

        else if (cmd == 3) {

            if (!check_zero_calibration()) {

                stop_all_motors();
            }
        }


        // ======================================
        // cmd=6
        // GUIによる歩行制御開始
        //
        // 現段階では実行禁止
        // ======================================

        else if (cmd == 6) {

            std::cerr

                << "[CTRL] Walking command blocked."

                << std::endl;

            stop_all_motors();
        }


        // ======================================
        // cmd=7：位置指令停止
        // ======================================

        else if (cmd == 7) {

            stop_all_motors();
        }


        // ======================================
        // cmd=9：ODrive状態診断
        // ======================================

        else if (cmd == 9) {

            display_odrive_status();
        }


        // ======================================
        // 停止要求の再確認
        // ======================================

        if (cmd != 0) {

            if (
                g_thread_safe_store.Get<int>("cmd") == 8
            ) {

                stop_all_motors();
            }

            g_thread_safe_store.Set<int>(
                "cmd",
                0
            );
        }


        // 制御コマンド確認周期：5ms
        std::this_thread::sleep_for(

            std::chrono::milliseconds(5)

        );
    }


    // プログラム終了時の停止処理
    stop_all_motors();
}

} // namespace


// ==========================================
// 制御スレッド開始
// ==========================================

void start_ctrl_thread() {

    std::cout

        << "[CTRL] Start."

        << std::endl;

    ctrl_thread = std::thread(
        ctrl_loop
    );
}


// ==========================================
// 制御スレッド終了
// ==========================================

void stop_ctrl_thread() {

    if (ctrl_thread.joinable()) {

        ctrl_thread.join();
    }

    std::cout

        << "[CTRL] Stopped."

        << std::endl;
}
