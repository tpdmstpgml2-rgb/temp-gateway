
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>

#include <chrono>
#include <cstring>
#include <cerrno>
#include <iostream>
#include <thread>
#include <cmath>

#include "constants.h"
#include "udj1_handler.h"
#include "can_utils.h"
#include "system_state.h"
#include "logger.h"
#include "thread_priority.h"
#include "global_variable.h"
#include "time_utils.h"


// ==========================================
// UDP通信設定
//
// GUIから16軸分のモータ位置指令を受信する。
// ==========================================

constexpr int UDP_UDJ1_PORT = 50000;
constexpr int EXPECTED_COUNT = 16;


// ==========================================
// 各モータのCANノードID
// ==========================================

static const int NODE_ID[EXPECTED_COUNT] = {
    1, 2, 3,       // 脚1
    4, 5, 6,       // 脚2
    7, 8, 9,       // 脚3
    10, 11, 12,    // 脚4
    13, 14,        // 胴体1
    15, 16         // 胴体2
};


// UDJ1受信処理用スレッド
static std::thread udj1_thread;


// ==========================================
// UDJ1パケット受信およびモータ制御処理
// ==========================================

static void udj1_loop() {

    // リアルタイムスレッドの優先度を設定
    set_fifo_priority(80);


    // ==========================================
    // UDPソケットの生成
    // ==========================================

    const int sock = socket(AF_INET, SOCK_DGRAM, 0);

    if (sock < 0) {

        std::cerr
            << "[UDJ1] socket() failed"
            << std::endl;

        return;
    }


    // UDP受信アドレスを設定
    sockaddr_in addr{};

    addr.sin_family = AF_INET;
    addr.sin_port = htons(UDP_UDJ1_PORT);
    addr.sin_addr.s_addr = INADDR_ANY;


    // UDP受信ポートに接続
    if (bind(sock, (sockaddr*)&addr, sizeof(addr)) < 0) {

        std::cerr
            << "[UDJ1] bind() failed"
            << std::endl;

        close(sock);

        return;
    }


    // ノンブロッキングモードに設定
    const int flags = fcntl(sock, F_GETFL, 0);

    if (
        flags < 0 ||
        fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0
    ) {

        close(sock);

        return;
    }


    // UDP受信バッファ
    uint8_t buf[1024];


    // ==========================================
    // メイン受信ループ
    // ==========================================

    while (!g_thread_safe_store.Get<bool>("fin")) {


        // 現在のシステム状態を取得
        const auto state =
            g_thread_safe_store.Get<SystemState>(
                "system_state"
            );


        // GUIからUDPパケットを受信
        const ssize_t len = recvfrom(
            sock,
            buf,
            sizeof(buf),
            0,
            nullptr,
            nullptr
        );


        // ==========================================
        // UDP受信エラーの確認
        // ==========================================

        if (len < 0) {

            if (
                errno == EAGAIN ||
                errno == EWOULDBLOCK ||
                errno == EINTR
            ) {

                std::this_thread::sleep_for(
                    std::chrono::milliseconds(10)
                );

                continue;
            }

            std::cerr
                << "[UDJ1] recvfrom() failed"
                << std::endl;

            break;
        }


        // ==========================================
        // システム状態の確認
        //
        // RUN状態以外では位置指令を送信しない。
        // ==========================================

        if (
            state != SystemState::RUN ||
            g_thread_safe_store.Get<SystemState>(
                "system_state"
            ) != SystemState::RUN
        ) {
            continue;
        }


        // ==========================================
        // パケットサイズおよび軸数の確認
        //
        // ヘッダ：8バイト
        // 位置指令：16軸 × 4バイト
        // 合計：72バイト
        // ==========================================

        if (
            len != 8 + EXPECTED_COUNT * 4 ||
            buf[4] != EXPECTED_COUNT
        ) {
            continue;
        }


        // UDJ1パケット識別子の確認
        if (std::memcmp(buf, "UDJ1", 4) != 0) {
            continue;
        }


        // ==========================================
        // チェックサムによる受信データの確認
        // ==========================================

        unsigned sum = 0;

        for (int i = 8; i < len; ++i) {

            sum += buf[i];
        }


        // チェックサムが一致しない場合は破棄する
        if (
            (sum & 0xffffu) !=
            (
                unsigned(buf[6]) |
                (unsigned(buf[7]) << 8)
            )
        ) {
            continue;
        }


        // ==========================================
        // モータ位置指令の取得
        // ==========================================

        float angles[EXPECTED_COUNT];

        std::memcpy(
            angles,
            buf + 8,
            sizeof(angles)
        );


        // ==========================================
        // 位置指令値の異常確認
        //
        // NaNまたは無限大を含むパケットは破棄する。
        // ==========================================

        bool valid = true;

        for (float q : angles) {

            if (!std::isfinite(q)) {

                valid = false;
            }
        }

        if (!valid) {
            continue;
        }


        // 現在時刻を取得
        const double t = now_time_sec();


        // 16軸分の位置指令をログに記録
        logger_push(t, angles);


        // ==========================================
        // 有効なモータへの位置指令送信
        // ==========================================

        for (int i = 0; i < EXPECTED_COUNT; i++) {


            // 駆動状態および停止指令を再確認
            if (
                g_thread_safe_store.Get<SystemState>(
                    "system_state"
                ) != SystemState::RUN ||
                g_thread_safe_store.Get<int>("cmd") == 8
            ) {

                break;
            }


            // constants.hで有効に設定された脚のみ
            // CAN通信による位置指令を送信する
            if (test_axis_enabled(NODE_ID[i])) {

                send_position(
                    NODE_ID[i],
                    angles[i]
                );
            }
        }
    }


    // 終了時にUDPソケットを解放
    close(sock);
}


// ==========================================
// UDJ1受信スレッド開始
// ==========================================

void start_udj1_thread() {

    std::cout
        << "[UDJ1] start / UDJ1パケット受信開始."
        << std::endl;

    udj1_thread = std::thread(udj1_loop);
}


// ==========================================
// UDJ1受信スレッド終了
// ==========================================

void stop_udj1_thread() {

    if (udj1_thread.joinable()) {

        udj1_thread.join();
    }

    std::cout
        << "[UDJ1] stopped / 終了しました."
        << std::endl;
}
