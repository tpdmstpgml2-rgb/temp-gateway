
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


// ==========================================
// ODrive CANコマンドID
// ==========================================

// Heartbeat情報
constexpr uint16_t kCmdHeartbeat = 0x001;

// エンコーダ位置・速度情報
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


// エンコーダ・Heartbeat受信スレッド
static std::thread encoder_thread;


// ログ保存用データ配列
static std::vector<EncoderSample> samples;


// ==========================================
// CANソケットの生成および初期化
// ==========================================

int open_can_socket(const char* ifname) {

    // CANソケットを生成する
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


    // CANインターフェース情報を取得する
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


    // CANソケットアドレスを設定する
    sockaddr_can addr{};

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;


    // CANインターフェースに接続する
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


    // ノンブロッキングモードに設定する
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
// エンコーダおよびHeartbeatデータ受信処理
//
// 全システム状態において、
// エンコーダとHeartbeatを受信する。
//
// エンコーダログへの保存は、
// RUN状態の場合のみ行う。
// ==========================================

void encoder_loop() {

    // 起動時に過去のデータを無効化する
    invalidate_encoder_feedback();
    invalidate_odrive_heartbeat();


    // CANソケットを初期化する
    const int sock = open_can_socket("can0");

    if (sock < 0) {

        std::cerr
            << "[ENC] CAN initialization failed."
            << std::endl;

        return;
    }


    // ログ保存用配列を初期化する
    samples.clear();
    samples.reserve(10000);


    std::cout
        << "[ENC] Encoder and Heartbeat receiver started."
        << std::endl;


    // ==========================================
    // メイン受信ループ
    // ==========================================

    while (!g_thread_safe_store.Get<bool>("fin")) {

        can_frame frame{};

        bool received_any = false;


        // 1回の処理における最大受信数を制限する
        for (int count = 0; count < 256; ++count) {

            // 終了フラグを確認する
            if (g_thread_safe_store.Get<bool>("fin")) {
                break;
            }


            // CANフレームを受信する
            ssize_t n = read(
                sock,
                &frame,
                sizeof(frame)
            );


            // ======================================
            // CAN受信エラーの確認
            // ======================================

            if (n < 0) {

                // 受信データがない場合
                if (
                    errno == EAGAIN ||
                    errno == EWOULDBLOCK
                ) {
                    break;
                }

                // シグナルによる割り込みの場合
                if (errno == EINTR) {
                    continue;
                }


                std::cerr
                    << "[ENC] read(CAN) failed"
                    << std::endl;


                // CAN受信異常時は全データを無効化する
                invalidate_encoder_feedback();
                invalidate_odrive_heartbeat();


                close(sock);

                return;
            }


            // 受信データがない場合
            if (n == 0) {
                break;
            }

            received_any = true;


            // ======================================
            // CANフレームの有効性確認
            // ======================================

            // 標準CANデータフレームのみ処理する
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


            // CANノードIDを取得する
            const int node_id =
                (frame.can_id >> 5) & 0x3F;


            // 制御対象のCANノードIDを確認する
            if (
                node_id < 1 ||
                node_id > NUM_ODRIVE_AXES
            ) {
                continue;
            }


            // ======================================
            // ODrive Heartbeatデータ受信処理
            //
            // CANコマンドID：0x001
            //
            // Byte 0～3 : Axis Error
            // Byte 4    : Axis State
            // Byte 5    : Procedure Result
            // Byte 6    : Trajectory Done
            // ======================================

            if (cmd == kCmdHeartbeat) {

                // Heartbeatデータ長の確認
                if (frame.can_dlc < 7) {
                    continue;
                }


                // Axis Errorを復元する
                const uint32_t axis_error =

                    static_cast<uint32_t>(
                        frame.data[0]
                    ) |

                    (
                        static_cast<uint32_t>(
                            frame.data[1]
                        ) << 8
                    ) |

                    (
                        static_cast<uint32_t>(
                            frame.data[2]
                        ) << 16
                    ) |

                    (
                        static_cast<uint32_t>(
                            frame.data[3]
                        ) << 24
                    );


                // 現在のODrive状態を取得する
                const uint8_t axis_state =
                    frame.data[4];


                // キャリブレーションなどの処理結果
                const uint8_t procedure_result =
                    frame.data[5];


                // 軌道完了フラグ
                const uint8_t trajectory_done =
                    frame.data[6];


                // 最新Heartbeat情報を共有領域に保存する
                update_odrive_heartbeat(

                    node_id,
                    axis_error,
                    axis_state,
                    procedure_result,
                    trajectory_done
                );


                // 次のCANフレームを処理する
                continue;
            }


            // ======================================
            // エンコーダデータ受信処理
            //
            // CANコマンドID：0x009
            //
            // Byte 0～3 : Position [turn]
            // Byte 4～7 : Velocity [turn/s]
            // ======================================

            if (
                cmd != kCmdGetEncoderEstimates ||
                frame.can_dlc != 8
            ) {
                continue;
            }


            // エンコーダ位置および速度
            float pos = 0.0f;
            float vel = 0.0f;


            // エンコーダ位置を復元する
            std::memcpy(
                &pos,
                &frame.data[0],
                4
            );


            // エンコーダ速度を復元する
            std::memcpy(
                &vel,
                &frame.data[4],
                4
            );


            // NaNおよび無限大を除外する
            if (
                !std::isfinite(pos) ||
                !std::isfinite(vel)
            ) {
                continue;
            }


            // ======================================
            // 最新エンコーダ情報を共有領域に保存
            //
            // INIT、CALIBRATED、READY、RUNの
            // 全状態でデータを更新する。
            // ======================================

            update_encoder_feedback(

                node_id,
                pos,
                vel
            );


            // ======================================
            // RUN状態の場合のみログを保存する
            // ======================================

            if (
                g_thread_safe_store.Get<SystemState>(
                    "system_state"
                ) == SystemState::RUN
            ) {

                samples.push_back({

                    now_time_sec(),

                    static_cast<uint8_t>(
                        node_id
                    ),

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


    // ==========================================
    // CAN受信終了処理
    // ==========================================

    // 全エンコーダデータを無効化する
    invalidate_encoder_feedback();

    // 全Heartbeatデータを無効化する
    invalidate_odrive_heartbeat();

    // CANソケットを解放する
    close(sock);
}


// ==========================================
// エンコーダログファイル名の生成
// ==========================================

std::string make_log_path() {

    // ログ保存用ディレクトリを作成する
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

    // 保存対象データを確認する
    if (samples.empty()) {

        std::cout
            << "[ENC] no samples to write"
            << std::endl;

        return;
    }


    // ログファイル名を生成する
    const std::string path =
        make_log_path();


    // CSVファイルを開く
    std::ofstream ofs(path);


    if (!ofs.is_open()) {

        std::cerr
            << "[ENC] file open failed"
            << std::endl;

        return;
    }


    // CSVヘッダを書き込む
    ofs << "time,node_id,pos,vel\n";


    // エンコーダデータを書き込む
    for (const auto& s : samples) {

        ofs << s.time << ','

            << static_cast<int>(
                s.node_id
            ) << ','

            << s.pos << ','

            << s.vel << '\n';
    }


    // 保存結果の確認
    if (!ofs) {

        std::cerr
            << "[ENC] CSV write failed"
            << std::endl;

        return;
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
// エンコーダ・Heartbeat受信スレッド開始
// ==========================================

void start_encoder_logger_thread() {

    std::cout

        << "[ENC] start / "

        << "エンコーダおよびHeartbeatデータの"

        << "受信を開始します．"

        << std::endl;


    encoder_thread = std::thread(
        encoder_loop
    );
}


// ==========================================
// エンコーダ・Heartbeat受信スレッド終了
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

        << "エンコーダおよびHeartbeatデータの"

        << "受信を終了しました．"

        << std::endl;
}
