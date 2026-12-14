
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


// ==========================================
// ODriveの状態定義
// ==========================================

constexpr uint32_t AXIS_STATE_FULL_CALIBRATION_SEQUENCE = 3;
constexpr uint32_t AXIS_STATE_CLOSED_LOOP_CONTROL = 8;


// ==========================================
// 実機駆動の許可設定
//
// 現段階ではセンサデータの確認のみを行う。
// 安全機能の実装および検証が完了するまで
// 実機駆動を許可しないこと。
// ==========================================

constexpr bool ENABLE_PHYSICAL_MOTION = false;


// ==========================================
// センサデータの有効時間
// ==========================================

constexpr long long ENCODER_TIMEOUT_MS = 100;
constexpr long long POT_TIMEOUT_MS = 500;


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
// 全モータの停止処理
//
// 有効・無効の設定に関係なく、
// 全モータにIDLE指令を送信する。
// ==========================================

static void stop_all_motors() {

    // GUIからの位置指令送信を停止するため、
    // システム状態を初期状態に戻す。
    g_thread_safe_store.Set<SystemState>(
        "system_state",
        SystemState::INIT
    );

    // 全モータに停止指令を送信する。
    for (const int id : NODE_ID) {

        stop_odrive(id);
    }

    std::cout
        << "[CTRL] IDLE commands sent. / "
        << "全モータに停止指令を送信しました．"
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
//
// 未受信または通信途絶の場合はfalseを返す。
// ==========================================

static bool check_pot_feedback() {

    const long long now_ms = monotonic_ms();

    const auto pot_values = g_pot_values.Back();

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
            now_ms - stamp;

        // センサデータの受信時刻を確認する。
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

        // ADC値の有効範囲を確認する。
        const int adc =
            pot_values[pico][ch];

        if (adc <= 0 || adc >= 4095) {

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
//
// 有効な全モータについて、
// 位置・速度・受信時刻を確認する。
// ==========================================

static bool check_encoder_feedback() {

    for (const int id : NODE_ID) {

        if (!test_axis_enabled(id)) {
            continue;
        }

        EncoderFeedback feedback{};

        // 最新のエンコーダデータを取得する。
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

        // 異常な数値データを除外する。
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
// 原点キャリブレーション開始位置の取得
//
// 従来の0 turnからの位置指令生成を廃止し、
// 現在のエンコーダ位置を開始位置とする。
// ==========================================

static bool initialize_calibration_position(
    std::array<double, 16>& initial_position,
    std::array<double, 16>& last_send_pos
) {

    if (!has_enabled_axis()) {

        std::cerr
            << "[CTRL] No enabled axis."
            << std::endl;

        return false;
    }

    // ポテンショメータ受信状態の確認
    if (!check_pot_feedback()) {
        return false;
    }

    // 全駆動対象軸のエンコーダ状態を確認する。
    if (!check_encoder_feedback()) {
        return false;
    }

    // 最新のポテンショメータ値を取得する。
    const auto pot_values = g_pot_values.Back();

    for (int i = 0; i < 16; ++i) {

        const int id = i + 1;

        if (!test_axis_enabled(id)) {
            continue;
        }

        EncoderFeedback feedback{};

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

        // 原点キャリブレーション開始位置
        initial_position[i] = feedback.pos;

        // 最初の位置指令を現在位置に設定する。
        last_send_pos[i] = feedback.pos;

        const int adc =
            pot_values[i / 3][i % 3];

        const int target =
            POT_DEFAULT_ANGLES[i];

        // 原点合わせ前のセンサ情報を表示する。
        std::cout
            << "[CTRL] Node " << id
            << " | Encoder=" << feedback.pos
            << " turn"
            << " | Velocity=" << feedback.vel
            << " turn/s"
            << " | POT=" << adc
            << " | Target=" << target
            << " | Error=" << target - adc
            << std::endl;
    }

    return true;
}


// ==========================================
// 原点キャリブレーションの事前確認
//
// 現段階では開始位置の取得と表示のみ行う。
// モータへの位置指令および絶対位置設定は
// 実行しない。
// ==========================================

static bool check_zero_calibration() {

    std::cout
        << "[CTRL] 原点キャリブレーションの"
        << "事前確認を開始します．"
        << std::endl;

    std::array<double, 16> initial_position{};
    std::array<double, 16> last_send_pos{};

    // エンコーダの現在位置を初期位置に設定する。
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
        << "[CTRL] Calibration precheck passed. / "
        << "原点合わせの事前確認が完了しました．"
        << std::endl;

    // 実際の原点合わせは未実施であるため、
    // READY状態には遷移させない。
    std::cout
        << "[CTRL] No movement performed."
        << std::endl;

    return true;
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
        // cmd = 8
        // 全モータの停止指令
        // ======================================

        if (cmd == 8) {

            stop_all_motors();

            g_thread_safe_store.Set<int>(
                "cmd", 0
            );
        }


        // ======================================
        // cmd = 3
        // 原点キャリブレーション事前確認
        //
        // モータを動かさず、POTおよび
        // エンコーダの現在値を確認する。
        // ======================================

        else if (cmd == 3) {

            if (!check_zero_calibration()) {

                stop_all_motors();
            }

            g_thread_safe_store.Set<int>(
                "cmd", 0
            );
        }


        // ======================================
        // cmd = 1, 2, 6
        //
        // ODriveキャリブレーション
        // 閉ループ制御開始
        // GUIによる駆動開始
        //
        // 安全機能が完成するまで実行しない。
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
                "cmd", 0
            );
        }


        // ======================================
        // cmd = 7
        // GUIからの位置指令停止
        // ======================================

        else if (cmd == 7) {

            stop_all_motors();

            g_thread_safe_store.Set<int>(
                "cmd", 0
            );
        }


        // 制御コマンド確認周期：5ms
        std::this_thread::sleep_for(
            std::chrono::milliseconds(5)
        );
    }

    // プログラム終了時にも全モータに
    // 停止指令を送信する。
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

    ctrl_thread = std::thread(ctrl_loop);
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
