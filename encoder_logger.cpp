
#include "encoder_logger.h"

#include <sys/stat.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>

#include <array>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
#include <cerrno>
#include <cmath>
#include <ctime>

#include "global_variable.h"
#include "system_state.h"
#include "time_utils.h"


namespace {

// ==========================================
// エンコーダログの保存設定
// ==========================================

constexpr const char* kLogDir = "logs";


// ODriveのエンコーダ情報取得コマンド
constexpr uint16_t kCmdGetEncoderEstimates = 0x009;


// ==========================================
// ログ保存用エンコーダデータ構造体
// ==========================================

struct EncoderSample {

    double time;
    uint8_t node_id;

    float pos;
    float vel;
};


// エンコーダ受信スレッド
static std::thread encoder_thread;


// ログ保存用データ配列
static std::vector<EncoderSample> samples;


// ==========================================
// CANソケットの生成および初期化
// ==========================================

int open_can_socket(const char* ifname) {

    int s = socket(
        PF_CAN,
        SOCK_RAW,
        CAN_RAW
    );

    if (s < 0) {

        std::cerr
            << "[ENC] socket(PF_CAN) failed"
            << std::endl;

        return -1;
    }


    // CANインターフェース情報の取得
    ifreq ifr{};

    std::strncpy(
        ifr.ifr_name,
        ifname,
        IFNAMSIZ - 1
    );


    if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) {

        std::cerr
            << "[ENC] ioctl(SIOCGIFINDEX) failed"
            << std::endl;

        close(s);

        return -1;
    }


    // CANソケットアドレスの設定
    sockaddr_can addr{};

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;


    // CANインターフェースへの接続
    if (
        bind(
            s,
            (sockaddr*)&addr,
            sizeof(addr)
        ) < 0
    ) {

        std::cerr
            << "[ENC] bind(CAN) failed"
            << std::endl;

        close(s);

        return -1;
    }


    // ノンブロッキングモードの設定
    int flags = fcntl(s, F_GETFL, 0);

    if (
        flags < 0 ||
        fcntl(
            s,
            F_SETFL,
            flags | O_NONBLOCK
        ) < 0
    ) {

        std::cerr
            << "[ENC] fcntl(O_NONBLOCK) failed"
            << std::endl;

        close(s);

        return -1;
    }

    return s;
}


// ==========================================
// エンコーダデータ受信処理
//
// 全システム状態においてデータを受信する。
// ログへの保存はRUN状態の場合のみ行う。
// ==========================================

void encoder_loop() {

    // 起動時に過去のデータを無効化する
    invalidate_encoder_feedback();


    // CANソケットを初期化する
    const int sock = open_can_socket("can0");

    if (sock < 0) {
        return;
    }


    // ログ保存用配列の初期化
    samples.clear();
    samples.reserve(10000);


    // ==========================================
    // メイン受信ループ
    // ==========================================

    while (!g_thread_safe_store.Get<bool>("fin")) {

        can_frame frame{};

        bool received_any = false;


        // 1回の処理における最大受信数を制限する
        for (int count = 0; count < 256; ++count) {


            // CANフレームを受信する
            ssize_t n = read(
                sock,
                &frame,
                sizeof(frame)
            );


            // CAN受信エラーの確認
            if (n < 0) {

                if (
                    errno == EAGAIN ||
                    errno == EWOULDBLOCK
                ) {
                    break;
                }

                std::cerr
                    << "[ENC] read(CAN) failed"
                    << std::endl;

                // CAN受信異常時は全データを無効化する
                invalidate_encoder_feedback();

                close(sock);

                return;
            }


            // 受信データがない場合
            if (n == 0) {
                break;
            }

            received_any = true;


            // ==========================================
            // CANフレームの有効性確認
            // ==========================================

            if (
                n != sizeof(frame) ||
                (
                    frame.can_id &
                    (
                        CAN_EFF_FLAG |
                        CAN_RTR_FLAG |
                        CAN_ERR_FLAG
                    )
                )
            ) {
                continue;
            }


            // CANコマンドIDを取得する
            const uint16_t cmd =
                frame.can_id & 0x1F;


            // エンコーダ情報以外は処理しない
            if (
                cmd != kCmdGetEncoderEstimates ||
                frame.can_dlc != 8
            ) {
                continue;
            }


            // CANノードIDを取得する
            const uint8_t node_id =
                static_cast<uint8_t>(
                    (frame.can_id >> 5) & 0x3F
                );


            // 制御対象のCANノードIDを確認する
            if (
                node_id < 1 ||
                node_id > NUM_ODRIVE_AXES
            ) {
                continue;
            }


            // ==========================================
            // エンコーダ位置・速度の復元
            // ==========================================

            float pos = 0.0f;
            float vel = 0.0f;


            // data[0] ～ data[3]：位置 [turn]
            std::memcpy(
                &pos,
                &frame.data[0],
                4
            );


            // data[4] ～ data[7]：速度 [turn/s]
            std::memcpy(
                &vel,
                &frame.data[4],
                4
            );


            // 異常な数値データを除外する
            if (
                !std::isfinite(pos) ||
                !std::isfinite(vel)
            ) {
                continue;
            }


            // ==========================================
            // 最新エンコーダ情報を共有領域に保存する
            //
            // INIT、CALIBRATED、READY、RUNの
            // 全状態でデータを更新する。
            // ==========================================

            update_encoder_feedback(
                node_id,
                pos,
                vel
            );


            // ==========================================
            // RUN状態の場合のみログに保存する
            // ==========================================

            if (
                g_thread_safe_store.Get<SystemState>(
                    "system_state"
                ) == SystemState::RUN
            ) {

                samples.push_back({

                    now_time_sec(),
                    node_id,
                    pos,
                    vel
                });
            }
        }


        // 受信データがない場合は2ms待機する
        if (!received_any) {

            std::this_thread::sleep_for(
                std::chrono::milliseconds(2)
            );
        }
    }


    // 受信終了時に全エンコーダデータを無効化する
    invalidate_encoder_feedback();


    // CANソケットの解放
    close(sock);
}


// ==========================================
// エンコーダログファイル名の生成
// ==========================================

std::string make_log_path() {

    // ログ保存用ディレクトリの作成
    mkdir(kLogDir, 0755);


    // 現在の日付および時刻を取得する
    auto t =
        std::chrono::system_clock::now();

    auto tt =
        std::chrono::system_clock::to_time_t(t);


    std::array<char, 32> ts_buf{};

    std::tm tm_buf{};


    localtime_r(
        &tt,
        &tm_buf
    );


    // ファイル名用の時刻文字列を生成する
    std::strftime(
        ts_buf.data(),
        ts_buf.size(),
        "%Y%m%d_%H%M%S",
        &tm_buf
    );


    return std::string(kLogDir)
        + "/encoder_"
        + ts_buf.data()
        + ".csv";
}


// ==========================================
// エンコーダログのCSV保存
// ==========================================

void write_log() {

    // 保存対象データの確認
    if (samples.empty()) {

        std::cout
            << "[ENC] no samples to write"
            << std::endl;

        return;
    }


    // ログファイルを生成する
    const std::string path =
        make_log_path();

    std::ofstream ofs(path);


    if (!ofs.is_open()) {

        std::cerr
            << "[ENC] file open failed"
            << std::endl;

        return;
    }


    // CSVヘッダの書き込み
    ofs << "time,node_id,pos,vel\n";


    // エンコーダデータの書き込み
    for (const auto& s : samples) {

        ofs << s.time << ','
            << static_cast<int>(s.node_id) << ','
            << s.pos << ','
            << s.vel << '\n';
    }


    std::cout
        << "[ENC] wrote "
        << samples.size()
        << " samples to "
        << path
        << std::endl;
}

} // namespace


// ==========================================
// エンコーダ受信スレッドの開始
// ==========================================

void start_encoder_logger_thread() {

    std::cout
        << "[ENC] start / "
        << "エンコーダデータの受信を開始します．"
        << std::endl;

    encoder_thread = std::thread(
        encoder_loop
    );
}


// ==========================================
// エンコーダ受信スレッドの終了
// ==========================================

void stop_encoder_logger_thread() {

    // 受信スレッドの終了を待つ
    if (encoder_thread.joinable()) {

        encoder_thread.join();
    }


    // 取得したエンコーダデータを保存する
    write_log();


    std::cout
        << "[ENC] stopped / "
        << "エンコーダデータの受信を終了しました．"
        << std::endl;
}
