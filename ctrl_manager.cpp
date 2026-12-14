
#include "ctrl_manager.h"
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>

#include <chrono>
#include <cstring>
#include <cerrno>
#include <iostream>
#include <thread>

#include "can_utils.h"
#include "global_variable.h"
#include "constants.h"


// ==========================================
// 制御通信およびODriveの状態設定
// ==========================================

constexpr int CTRL_PORT = 60000;

constexpr uint32_t AXIS_STATE_FULL_CALIBRATION_SEQUENCE = 3;
constexpr uint32_t AXIS_STATE_CLOSED_LOOP_CONTROL = 8;


// 各モータのCANノードID
static const int NODE_ID[16] = {
    1, 2, 3, 4,
    5, 6, 7, 8,
    9, 10, 11, 12,
    13, 14, 15, 16
};

static std::thread ctrl_thread;


// ==========================================
// ポテンショメータを用いた原点キャリブレーション
// ==========================================

static bool calibrate_zero_position() {

    std::cout
        << "[CTRL] Potentiometer zero calibration command received. / "
        << "ポテンショメータゼロ点キャリブレーションを行います．"
        << std::endl;

    // 各関節のキャリブレーション完了状態
    std::array<bool, 16> calibrated{};

    // 各モータへの位置指令値
    std::array<double, 16> last_send_pos{0.0};


    // キャリブレーション時のモータ回転方向
    // 符号はモータおよびセンサの取り付け方向に依存する
    const std::array<float, 16> vec_pm{
        -1.0f, -1.0f,  1.0f,  // 脚1
        -1.0f, -1.0f, -1.0f,  // 脚2
        -1.0f, -1.0f,  1.0f,  // 脚3
         1.0f,  1.0f, -1.0f,  // 脚4
        -1.0f, -1.0f,         // 胴体1
        -1.0f, -1.0f          // 胴体2
    };


    // 各関節のポテンショメータ許容誤差
    const std::array<float, 16> clam_val{
        50.0f, 50.0f, 200.0f,  // 脚1
        50.0f, 50.0f, 200.0f,  // 脚2
        50.0f, 50.0f, 200.0f,  // 脚3
        50.0f, 50.0f, 200.0f,  // 脚4
        100.0f, 100.0f,       // 胴体1
        100.0f, 100.0f        // 胴体2
    };


    // 1脚あたり3関節をキャリブレーションする
    constexpr int kCalibGroupSize = 3;

    // 胴体関節はキャリブレーション対象外
    constexpr int kCalibEndIndex = 12;

    int current_group = 0;
    int last_logged_group = -1;


    // 無効化されたモータは最初から完了状態とする
    for (int i = 0; i < 16; ++i) {
        calibrated[i] = !test_axis_enabled(i + 1);
    }


    // キャリブレーションの制限時間を30秒とする
    const auto deadline =
        std::chrono::steady_clock::now()
        + std::chrono::seconds(30);


    while (true) {

        // 終了指令・制御指令変更・タイムアウトの確認
        if (
            g_thread_safe_store.Get<bool>("fin") ||
            g_thread_safe_store.Get<int>("cmd") != 3 ||
            std::chrono::steady_clock::now() >= deadline
        ) {
            return false;
        }


        // 全対象関節のキャリブレーション完了判定
        bool all_done = true;

        for (const auto v : calibrated) {
            if (!v) {
                all_done = false;
                break;
            }
        }

        if (all_done) {
            break;
        }


        // 有効な脚のポテンショメータ受信状態を確認
        // 500ms以上更新されていない場合は異常終了する
        for (int i = 0; i < 12; ++i) {

            if (!test_axis_enabled(i + 1)) {
                continue;
            }

            const auto stamp = g_pot_stamp[i / 3].load();

            if (!stamp || monotonic_ms() - stamp > 500) {

                std::cerr
                    << "[CTRL] missing/stale POT: "
                    << i
                    << std::endl;

                return false;
            }
        }


        // 最新のポテンショメータ値を取得
        const auto pot_values = g_pot_values.Back();


        // 現在キャリブレーション中の脚を判定
        const int group_start =
            current_group * kCalibGroupSize;

        const int group_end =
            group_start + kCalibGroupSize;


        // キャリブレーション開始情報を表示
        if (
            current_group != last_logged_group &&
            group_start < kCalibEndIndex
        ) {

            std::cout
                << "[CTRL] Calib group "
                << current_group
                << " (" << group_start
                << ".." << (group_end - 1)
                << ") start"
                << std::endl;

            last_logged_group = current_group;
        }


        // 各関節の原点位置合わせ
        for (int i = 0; i < 16; ++i) {

            // 完了済みまたは無効な関節は処理しない
            if (calibrated[i]) {
                continue;
            }

            // 現在の対象脚以外は処理しない
            if (
                i < kCalibEndIndex &&
                (i < group_start || i >= group_end)
            ) {
                continue;
            }


            // 現在のADC値を取得
            const int now = pot_values[i / 3][i % 3];

            const float now_rot =
                static_cast<float>(now)
                / 4095.0f + 1.5f;


            // ADC値が異常な場合はキャリブレーションを中止
            if (now <= 0 || now >= 4095) {
                return false;
            }


            // 原点基準値を取得
            const int target = POT_DEFAULT_ANGLES[i];

            const float target_rot =
                static_cast<float>(target)
                / 4095.0f + 1.5f;


            // 現在値および目標値を表示
            std::cout
                << "[CTRL] Joint " << i
                << ": pot=" << now
                << " (" << now_rot << " rot), "
                << "target=" << target
                << " (" << target_rot << " rot)"
                << std::endl;


            // 1回あたりのモータ位置指令変化量 [turn]
            const float rot_diff = 0.1f;


            // 原点との差が許容誤差以上の場合は位置指令を更新
            if (std::abs(target - now) > clam_val[i]) {

                last_send_pos[i] +=
                    ((now < target) ? rot_diff : -rot_diff)
                    * vec_pm[i];

                const float send_pos = last_send_pos[i];

                // 配列番号は0始まり、CANノードIDは1始まり
                send_position(i + 1, send_pos);

            } else {

                // 許容誤差範囲内の場合は完了とする
                calibrated[i] = true;
            }
        }


        // 現在の脚のキャリブレーション完了判定
        bool group_done = true;

        for (
            int i = group_start;
            i < group_end && i < kCalibEndIndex;
            ++i
        ) {

            if (!calibrated[i]) {
                group_done = false;
                break;
            }
        }


        // 完了した場合は次の脚へ移行
        if (group_done && group_start < kCalibEndIndex) {

            std::cout
                << "[CTRL] Calib group "
                << current_group
                << " (" << group_start
                << ".." << (group_end - 1)
                << ") done"
                << std::endl;

            ++current_group;
        }


        std::cout << std::endl << std::endl;


        // キャリブレーション制御周期：100ms
        std::this_thread::sleep_for(
            std::chrono::milliseconds(100)
        );
    }


    // 有効なモータのみ現在位置を原点として設定
    for (int i = 0; i < 16; ++i) {

        if (test_axis_enabled(i + 1)) {

            send_set_absolute_position(
                i + 1,
                0.0f
            );
        }
    }


    // 原点設定後の待機
    std::this_thread::sleep_for(
        std::chrono::milliseconds(1000)
    );


    std::cout
        << "[CTRL] Potentiometer zero calibration done. / "
        << "ポテンショメータゼロ点キャリブレーションを完了しました．"
        << std::endl;

    return true;
}


// ==========================================
// 制御コマンド処理スレッド
// ==========================================

static void ctrl_loop() {

    // UDPソケットを生成
    const int sock = socket(AF_INET, SOCK_DGRAM, 0);

    if (sock < 0) {
        std::cerr << "[CTRL] socket() failed" << std::endl;
        return;
    }


    // 制御通信アドレスを設定
    sockaddr_in addr{};

    addr.sin_family = AF_INET;
    addr.sin_port = htons(CTRL_PORT);
    addr.sin_addr.s_addr = INADDR_ANY;


    if (bind(sock, (sockaddr*)&addr, sizeof(addr)) < 0) {

        std::cerr << "[CTRL] bind() failed" << std::endl;

        close(sock);
        return;
    }


    // ソケットをノンブロッキングモードに設定
    const int flags = fcntl(sock, F_GETFL, 0);

    if (
        flags < 0 ||
        fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0
    ) {

        std::cerr
            << "[CTRL] fcntl(O_NONBLOCK) failed"
            << std::endl;

        close(sock);
        return;
    }


    std::cout
        << "[CTRL] listening CTRL on "
        << CTRL_PORT
        << std::endl;


    // 終了指令が入力されるまで制御処理を繰り返す
    while (!g_thread_safe_store.Get<bool>("fin")) {


        // 共有データから制御コマンドを取得
        const int8_t cmd = static_cast<int8_t>(
            g_thread_safe_store.Get<int>("cmd")
        );


        // 現在のシステム状態を取得
        const SystemState state =
            g_thread_safe_store.Get<SystemState>(
                "system_state"
            );


        // ==========================================
        // cmd = 1
        // ODriveキャリブレーション開始
        // ==========================================

        if (cmd == 1 && state == SystemState::INIT) {

            std::cout
                << "[CTRL] Start calibration command received. / "
                << "キャリブレーション開始コマンドを受信しました．"
                << std::endl;


            // 有効なモータにのみ指令を送信
            for (const auto& id : NODE_ID) {

                if (test_axis_enabled(id)) {

                    send_axis_state(
                        id,
                        AXIS_STATE_FULL_CALIBRATION_SEQUENCE
                    );
                }
            }


            // 最大15秒間待機し、停止指令も確認する
            for (int k = 0; k < 150; ++k) {

                if (
                    g_thread_safe_store.Get<int>("cmd") != 1 ||
                    g_thread_safe_store.Get<bool>("fin")
                ) {
                    break;
                }

                std::this_thread::sleep_for(
                    std::chrono::milliseconds(100)
                );
            }


            // コマンド変更または終了指令時は全モータを停止
            if (
                g_thread_safe_store.Get<int>("cmd") != 1 ||
                g_thread_safe_store.Get<bool>("fin")
            ) {

                for (auto id : NODE_ID) {
                    stop_odrive(id);
                }

                continue;
            }


            // キャリブレーション指令送信後の状態更新
            // ODriveからの完了応答はここでは確認していない
            g_thread_safe_store.Set<SystemState>(
                "system_state",
                SystemState::CALIBRATED
            );


            std::cout
                << "[CTRL] Calibration sequence sent. / "
                << "キャリブレーションシーケンスを送信しました．"
                << std::endl;
        }


        // ==========================================
        // cmd = 2
        // 閉ループ制御開始
        // ==========================================

        else if (
            cmd == 2 &&
            state == SystemState::CALIBRATED
        ) {

            // 有効なモータのみ閉ループ制御を開始
            for (const auto& id : NODE_ID) {

                if (test_axis_enabled(id)) {

                    send_axis_state(
                        id,
                        AXIS_STATE_CLOSED_LOOP_CONTROL
                    );
                }
            }

            g_thread_safe_store.Set<int>("cmd", 0);
        }


        // ==========================================
        // cmd = 3
        // ポテンショメータ原点キャリブレーション
        // ==========================================

        else if (
            cmd == 3 &&
            state == SystemState::CALIBRATED
        ) {

            // キャリブレーションに失敗した場合は全軸停止
            if (!calibrate_zero_position()) {

                for (auto id : NODE_ID) {
                    stop_odrive(id);
                }

                g_thread_safe_store.Set<SystemState>(
                    "system_state",
                    SystemState::INIT
                );

                g_thread_safe_store.Set<int>("cmd", 0);

                continue;
            }


            // キャリブレーション完了後、駆動準備状態に移行
            g_thread_safe_store.Set<SystemState>(
                "system_state",
                SystemState::READY
            );
        }


        // ==========================================
        // cmd = 6
        // GUIからの位置指令による駆動開始
        // ==========================================

        else if (
            cmd == 6 &&
            state == SystemState::READY
        ) {

            g_thread_safe_store.Set<SystemState>(
                "system_state",
                SystemState::RUN
            );
        }


        // ==========================================
        // cmd = 7
        // 位置指令の送信停止
        // モータのトルクは解除されない
        // ==========================================

        else if (
            cmd == 7 &&
            state == SystemState::RUN
        ) {

            g_thread_safe_store.Set<SystemState>(
                "system_state",
                SystemState::READY
            );
        }


        // ==========================================
        // cmd = 8
        // 全モータに停止指令を送信
        // ==========================================

        else if (cmd == 8) {

            g_thread_safe_store.Set<SystemState>(
                "system_state",
                SystemState::INIT
            );


            // 安全のため有効・無効に関係なく全軸に停止指令
            for (const auto& id : NODE_ID) {
                stop_odrive(id);
            }

            g_thread_safe_store.Set<int>("cmd", 0);
        }


        // 制御コマンド確認周期：5ms
        std::this_thread::sleep_for(
            std::chrono::milliseconds(5)
        );
    }


    // プログラム終了時は全モータに停止指令を送信
    for (auto id : NODE_ID) {
        stop_odrive(id);
    }

    close(sock);
}


// ==========================================
// 制御スレッド開始
// ==========================================

void start_ctrl_thread() {

    std::cout
        << "[CTRL] Start. / "
        << "コントロールコマンド受信開始．"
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
        << "[CTRL] Stopped. / 終了しました．"
        << std::endl;
}
