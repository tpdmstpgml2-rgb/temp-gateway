
#include "can_utils.h"
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#include <cstring>
#include <cstdio>


// ==========================================
// CAN通信ソケット
// ==========================================

static int can_sock = -1;


// ==========================================
// ODrive CANコマンドおよび状態定義
// ==========================================

constexpr uint16_t CMD_SET_AXIS_REQUESTED_STATE = 0x007;
constexpr uint32_t AXIS_STATE_IDLE = 1;
constexpr uint16_t CMD_GET_ENCODER_ESTIMATES = 0x009;
constexpr uint16_t CMD_SET_INPUT_POS = 0x00C;
constexpr uint16_t CMD_SET_ABSOLUTE_POSITION = 0x019;


// ==========================================
// CAN通信の初期化
//
// 戻り値：
// true  : 初期化成功
// false : 初期化失敗
// ==========================================

bool can_init(const char* ifname) {

    // CANインターフェース名の確認
    if (!ifname || std::strlen(ifname) >= IFNAMSIZ) {
        return false;
    }

    // CANソケットの生成
    can_sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);

    // ソケット生成失敗時の処理
    if (can_sock < 0) {
        std::perror("[CAN] socket");
        return false;
    }

    // CANインターフェース情報の取得
    ifreq ifr{};

    std::strncpy(
        ifr.ifr_name,
        ifname,
        IFNAMSIZ - 1
    );

    // インターフェース取得失敗時の処理
    if (ioctl(can_sock, SIOCGIFINDEX, &ifr) < 0) {
        std::perror("[CAN] SIOCGIFINDEX");
        can_close();
        return false;
    }

    // CANソケットアドレスの設定
    sockaddr_can addr{};

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    // CANインターフェースへの接続
    if (
        bind(
            can_sock,
            (sockaddr*)&addr,
            sizeof(addr)
        ) < 0
    ) {
        std::perror("[CAN] bind");
        can_close();
        return false;
    }

    // CAN通信初期化成功
    return true;
}


// ==========================================
// CAN通信の終了
// ==========================================

void can_close() {

    if (can_sock >= 0) {

        close(can_sock);

        // ソケットの二重解放を防止する
        can_sock = -1;
    }
}


// ==========================================
// ODriveの軸状態を変更する
//
// node_id : CANノードID
// state   : ODriveの要求状態
// ==========================================

void send_axis_state(
    const int node_id,
    const uint32_t state
) {

    can_frame f{};

    f.can_id =
        (node_id << 5)
        | CMD_SET_AXIS_REQUESTED_STATE;

    f.can_dlc = 4;

    // 状態指令をCANデータ領域に格納
    std::memcpy(f.data, &state, 4);

    // CANフレームを送信
    write(can_sock, &f, sizeof(f));
}


// ==========================================
// モータ位置指令の送信
//
// node_id : CANノードID
// pos     : モータ位置指令 [turn]
// ==========================================

void send_position(
    const int node_id,
    const float pos
) {

    can_frame f{};

    f.can_id =
        (node_id << 5)
        | CMD_SET_INPUT_POS;

    f.can_dlc = 4;

    // 位置指令値をCANデータ領域に格納
    std::memcpy(f.data, &pos, 4);

    // CANフレームを送信
    write(can_sock, &f, sizeof(f));
}


// ==========================================
// 任意のCANフレームを送信する
//
// can_id : CAN識別子
// data   : 送信データ
// dlc    : データ長
// ==========================================

void send_can_raw(
    const uint32_t can_id,
    const uint8_t* data,
    const uint8_t dlc
) {

    struct can_frame f{};

    f.can_id = can_id;
    f.can_dlc = dlc;

    // 送信データをCANフレームに格納
    std::memcpy(f.data, data, dlc);

    // CANフレームを送信
    write(can_sock, &f, sizeof(f));
}


// ==========================================
// ODriveの絶対位置を設定する
//
// node_id : CANノードID
// pos     : 設定する絶対位置 [turn]
//
// ポテンショメータによる原点補正後の
// エンコーダ位置設定に使用する。
// ==========================================

void send_set_absolute_position(
    const int node_id,
    const float pos
) {

    can_frame f{};

    f.can_id =
        (node_id << 5)
        | CMD_SET_ABSOLUTE_POSITION;

    f.can_dlc = 4;

    // 絶対位置データを格納
    std::memcpy(f.data, &pos, 4);

    // CANフレームを送信
    write(can_sock, &f, sizeof(f));
}


// ==========================================
// ODriveのエンコーダ位置を取得する
//
// node_id : 受信したCANノードID
// pos     : エンコーダ位置 [turn]
//
// 戻り値：
// true  : 位置データ取得成功
// false : 位置データ取得失敗
// ==========================================

bool get_position_only(
    int& node_id,
    float& pos
) {

    can_frame f{};

    // CANフレームを受信
    int n = read(
        can_sock,
        &f,
        sizeof(f)
    );

    // 受信失敗時の処理
    if (n <= 0) {
        return false;
    }

    // CANコマンドIDを取得
    uint16_t cmd = f.can_id & 0x1F;

    // エンコーダ情報以外のデータは処理しない
    if (cmd != CMD_GET_ENCODER_ESTIMATES) {
        return false;
    }

    // CANノードIDを取得
    node_id = f.can_id >> 5;

    // 位置データのみ取得する
    // data[0] ～ data[3]を使用する
    std::memcpy(&pos, f.data, 4);

    return true;
}


// ==========================================
// ODriveの駆動停止
//
// 軸状態をIDLEに変更し、
// モータのトルクを解除する。
// ==========================================

void stop_odrive(int node_id) {

    send_axis_state(
        node_id,
        AXIS_STATE_IDLE
    );
}
