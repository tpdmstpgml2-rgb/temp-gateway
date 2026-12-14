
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


// ==========================================
// ODriveの状態定義
// ==========================================

constexpr uint32_t AXIS_STATE_FULL_CALIBRATION_SEQUENCE = 3;
constexpr uint32_t AXIS_STATE_CLOSED_LOOP_CONTROL = 8;


// ==========================================
// 実機駆動の許可設定
//
// 安全機能の実装および検証が完了するまで
// 実機駆動を禁止する。
// ==========================================

constexpr bool ENABLE_PHYSICAL_MOTION = false;


// ==========================================
// センサデータの有効時間 [ms]
// ==========================================

constexpr long long ENCODER_TIMEOUT_MS = 100;
constexpr long long POT_TIMEOUT_MS = 500;
constexpr long long HEARTBEAT_TIMEOUT_MS = 500;


// ==========================================
// 各モータのCANノードID
// ==========================================

static const int NODE_ID[16] = {
    1, 2, 3,       // 脚1
    4, 5, 6,       // 脚2
    7, 8, 9,       // 脚3
    10, 11, 12,    // 脚4
    13, 14,        // 胴体1
    15, 16         // 胴体2
};


// 制御処理用スレッド
static std::thread ctrl_thread;


// ==========================================
// 全モータへの停止指令
//
// 有効・無効の設定に関係なく、
// 全モータにIDLE指令を送信する。
// ==========================================

static void stop_all_motors() {

    // GUIからの位置指令送信を停止する。
    g_thread_safe_store.Set<SystemState>(
        "system_state",
        SystemState::INIT
    );

    // 全モータにIDLE指令を送信する。
    for (const int id : NODE_ID) {

        stop_odrive(id);
    }

    std::cout
        << "[CTRL] IDLE commands requested. / "
        << "全モータに停止指令を要求しました．"
        << std::endl;
}


// ==========================================
// 有効な駆動軸の存在確認
// ==========================================

static bool has_enabled_axis() {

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

static bool check_pot_feedback() {

    const auto pot_values =
        g_pot_values.Back();

    for (int i = 0; i < 12; ++i) {

        // 無効なモータは確認対象外とする。
        if (!test_axis_enabled(i + 1)) {
            continue;
        }

        const int pico = i / 3;
        const int ch = i % 3;

        const long long stamp =
            g_pot_stamp[pico].load();

        const long long age =
            monotonic_ms() - stamp;


        // 最終受信時刻の確認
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

        if (
            adc <= 0 ||
            adc >= 4095
        ) {

            std::cerr
                << "[CTRL] Invalid POT value: Node "
                << i + 1
                << ", ADC="
                << adc
                << std::endl;

            return false;
        }
    }

    return true;
}


// ==========================================
// エンコーダフィードバックの確認
// ==========================================

static bool check_encoder_feedback() {

    for (const int id : NODE_ID) {

        if (!test_axis_enabled(id)) {
            continue;
        }

        EncoderFeedback feedback{};


        // 最新エンコーダデータの取得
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


        // 異常な数値データの確認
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
// ODrive Heartbeatおよびエラー状態の確認
//
// 有効な全駆動軸について、
// Heartbeatの受信状態とAxis Errorを確認する。
// ==========================================

static bool check_odrive_health() {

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


        // Heartbeat受信状態の確認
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


        // ODriveエラー状態の確認
        if (heartbeat.axis_error != 0) {

            std::cerr
                << "[CTRL] ODrive error: Node "
                << id
                << " | Axis Error=0x"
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
// 原点キャリブレーション開始位置の取得
//
// 現在のエンコーダ位置を開始位置とする。
// この関数では駆動指令を送信しない。
// ==========================================

static bool initialize_calibration_position(

    std::array<double, 16>& initial_position,

    std::array<double, 16>& last_send_pos

) {

    // 有効な駆動軸の確認
    if (!has_enabled_axis()) {
        return false;
    }


    // ODriveの受信状態およびエラー確認
    if (!check_odrive_health()) {
        return false;
    }


    // ポテンショメータ受信状態の確認
    if (!check_pot_feedback()) {
        return false;
    }


    // エンコーダ受信状態の確認
    if (!check_encoder_feedback()) {
        return false;
    }


    // 最新ポテンショメータ値の取得
    const auto pot_values =
        g_pot_values.Back();


    for (int i = 0; i < 16; ++i) {

        const int id = i + 1;

        if (!test_axis_enabled(id)) {
            continue;
        }

        EncoderFeedback feedback{};

        ODriveHeartbeat heartbeat{};


        // 現在のエンコーダ位置を取得する。
        if (
            !get_encoder_feedback(
                id,
                feedback,
                ENCODER_TIMEOUT_MS
            )
        ) {
            return false;
        }


        // 最新Heartbeatを取得する。
        if (
            !get_odrive_heartbeat(
                id,
                heartbeat,
                HEARTBEAT_TIMEOUT_MS
            )
        ) {
            return false;
        }


        // エラー状態を再確認する。
        if (heartbeat.axis_error != 0) {
            return false;
        }


        // 現在位置を開始位置として保存する。
        initial_position[i] = feedback.pos;

        last_send_pos[i] = feedback.pos;


        // ポテンショメータ現在値と目標値
        const int adc =
            pot_values[i / 3][i % 3];

        const int target =
            POT_DEFAULT_ANGLES[i];


        // 原点合わせ前のセンサ情報を表示する。
        std::cout

            << "[CTRL] Node " << id

            << " | Encoder="
            << feedback.pos
            << " turn"

            << " | Velocity="
            << feedback.vel
            << " turn/s"

            << " | POT="
            << adc

            << " | Target="
            << target

            << " | Error="
            << target - adc

            << " | Axis State="
            << static_cast<int>(
                heartbeat.axis_state
            )

            << std::endl;
    }

    return true;
}


// ==========================================
// 原点キャリブレーションの事前確認
//
// モータを動かさず、現在位置、POT値、
// Heartbeatおよびエラー状態を確認する。
// ==========================================

static bool check_zero_calibration() {

    std::cout
        << "[CTRL] 原点キャリブレーションの"
        << "事前確認を開始します．"
        << std::endl;


    std::array<double, 16> initial_position{};

    std::array<double, 16> last_send_pos{};


    // 原点合わせ開始位置の取得
    if (
        !initialize_calibration_position(
            initial_position,
            last_send_pos
        )
    ) {

        std::cerr
            << "[CTRL] Calibration precheck failed."
            << std::endl;

        return false;
    }


    std::cout
        << "[CTRL] Calibration precheck passed."
        << std::endl;

    std::cout
        << "[CTRL] No movement performed."
        << std::endl;


    // 実際の原点合わせは未実施であるため、
    // READY状態には遷移させない。

    return true;
}


// ==========================================
// ODriveのAxis State表示
//
// 未確認の状態番号は数値として表示する。
// ==========================================

static const char* axis_state_name(
    uint8_t state
) {

    switch (state) {

        case 0:
            return "UNDEFINED";

        case 1:
            return "IDLE";

        case 3:
            return "FULL_CALIBRATION_SEQUENCE";

        case 4:
            return "MOTOR_CALIBRATION";

        case 8:
            return "CLOSED_LOOP_CONTROL";

        default:
            return "OTHER";
    }
}


// ==========================================
// ODriveの状態診断
//
// cmd=9によって実行する。
// 駆動指令は送信しない。
// ==========================================

static void display_odrive_status() {

    std::cout
        << "\n========================================"
        << std::endl;

    std::cout
        << "[CTRL] ODrive status check"
        << std::endl;

    std::cout
        << "========================================"
        << std::endl;


    for (const int id : NODE_ID) {

        // 無効な駆動軸は確認対象外とする。
        if (!test_axis_enabled(id)) {
            continue;
        }

        ODriveHeartbeat heartbeat{};

        EncoderFeedback encoder{};


        // Heartbeat受信状態の確認
        if (
            !get_odrive_heartbeat(
                id,
                heartbeat,
                HEARTBEAT_TIMEOUT_MS
            )
        ) {

            std::cerr
                << "[CTRL] Node " << id
                << " | Heartbeat timeout"
                << std::endl;

            continue;
        }


        // ノード番号
        std::cout
            << "[CTRL] Node "
            << id
            << std::endl;


        // Axis Error
        std::cout
            << "  Axis Error       : 0x"
            << std::hex
            << heartbeat.axis_error
            << std::dec
            << std::endl;


        // Axis State
        std::cout
            << "  Axis State       : "
            << static_cast<int>(
                heartbeat.axis_state
            )
            << " ("
            << axis_state_name(
                heartbeat.axis_state
            )
            << ")"
            << std::endl;


        // Procedure Result
        std::cout
            << "  Procedure Result : "
            << static_cast<int>(
                heartbeat.procedure_result
            )
            << std::endl;


        // Trajectory Done
        std::cout
            << "  Trajectory Done  : "
            << static_cast<int>(
                heartbeat.trajectory_done
            )
            << std::endl;


        // Heartbeatデータの経過時間
        std::cout
            << "  Heartbeat Age    : "
            << monotonic_ms() - heartbeat.stamp_ms
            << " ms"
            << std::endl;


        // エンコーダ情報の取得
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
                << std::endl;

            std::cout
                << "  Velocity         : "
                << encoder.vel
                << " turn/s"
                << std::endl;

            std::cout
                << "  Encoder Age      : "
                << monotonic_ms() - encoder.stamp_ms
                << " ms"
                << std::endl;

        } else {

            std::cout
                << "  Encoder          : TIMEOUT"
                << std::endl;
        }


        // エラーコードの確認結果
        if (heartbeat.axis_error == 0) {

            std::cout
                << "  Axis Error Check : NO ERROR REPORTED"
                << std::endl;

        } else {

            std::cout
                << "  Axis Error Check : ERROR"
                << std::endl;
        }

        std::cout
            << "----------------------------------------"
            << std::endl;
    }

    std::cout
        << "[CTRL] Status check completed.\n"
        << std::endl;
}


// ==========================================
// 制御コマンド処理スレッド
// ==========================================

static void ctrl_loop() {

    std::cout
        << "[CTRL] 制御コマンド処理を開始します．"
        << std::endl;

    std::cout
        << "[CTRL] Physical motion enabled: "
        << ENABLE_PHYSICAL_MOTION
        << std::endl;


    while (!g_thread_safe_store.Get<bool>("fin")) {

        const int cmd =
            g_thread_safe_store.Get<int>("cmd");


        // ======================================
        // cmd=8
        // 全モータへの停止指令
        // ======================================

        if (cmd == 8) {

            stop_all_motors();

            g_thread_safe_store.Set<int>(
                "cmd",
                0
            );
        }


        // ======================================
        // cmd=3
        // 原点キャリブレーション事前確認
        // ======================================

        else if (cmd == 3) {

            if (!check_zero_calibration()) {

                stop_all_motors();
            }

            // 診断中に停止要求が入力された場合は
            // 停止要求を優先する。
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


        // ======================================
        // cmd=1, 2, 6
        //
        // 安全機能が完成するまで、
        // 実機駆動を禁止する。
        // ======================================

        else if (

            cmd == 1 ||

            cmd == 2 ||

            cmd == 6

        ) {

            std::cerr
                << "[CTRL] Motion command blocked: "
                << cmd
                << " / 実機駆動は禁止されています．"
                << std::endl;

            stop_all_motors();

            g_thread_safe_store.Set<int>(
                "cmd",
                0
            );
        }


        // ======================================
        // cmd=7
        // GUIからの位置指令停止
        // ======================================

        else if (cmd == 7) {

            stop_all_motors();

            g_thread_safe_store.Set<int>(
                "cmd",
                0
            );
        }


        // ======================================
        // cmd=9
        // ODriveの状態およびエラー情報の表示
        // ======================================

        else if (cmd == 9) {

            display_odrive_status();

            // 診断中の停止要求を確認する。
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


    // プログラム終了時にも停止指令を要求する。
    stop_all_motors();
}


// ==========================================
// 制御スレッド開始
// ==========================================

void start_ctrl_thread() {

    std::cout
        << "[CTRL] Start. / "
        << "制御スレッドを起動します．"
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
        << "[CTRL] Stopped. / "
        << "制御スレッドを終了しました．"
        << std::endl;
}
