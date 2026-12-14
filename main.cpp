
#include <iostream>

#include "can_utils.h"
#include "ctrl_manager.h"
#include "logger.h"
#include "pot_handler.h"
#include "udj1_handler.h"
#include "encoder_logger.h"
#include "thread_safe_store.h"
#include "stdin_writer.h"
#include "global_variable.h"


int main() {

    // ==========================================
    // ゲートウェイプログラムの起動
    // ==========================================

    std::cout
        << "[GW] Gateway Start. / "
        << "ゲートウェイマイコンを起動します．"
        << std::endl;


    // ==========================================
    // CAN通信の初期化
    //
    // 初期化に失敗した場合は，
    // 各種制御スレッドを起動せず終了する．
    // ==========================================

    if (!can_init("can0")) {

        std::cerr
            << "[GW] CAN initialization failed. / "
            << "CAN通信の初期化に失敗しました．"
            << std::endl;

        return 1;
    }

    std::cout
        << "[GW] CAN initialization succeeded. / "
        << "CAN通信の初期化に成功しました．"
        << std::endl;


    // ==========================================
    // スレッド間共有変数の初期化
    // ==========================================

    // プログラム終了フラグ
    // trueに設定すると各スレッドが終了する．
    g_thread_safe_store.Set<bool>("fin", false);

    // ポテンショメータ値の表示時間 [s]
    g_thread_safe_store.Set<int>("pot", 0);

    // 制御コマンドの初期値
    g_thread_safe_store.Set<int>("cmd", 0);

    // システム状態を初期状態に設定する．
    g_thread_safe_store.Set<SystemState>(
        "system_state",
        SystemState::INIT
    );


    // ==========================================
    // 各種通信・制御スレッドの起動
    // ==========================================

    std::cout
        << "[GW] Start threads. / "
        << "通信スレッドを起動します．"
        << std::endl;

    // ポテンショメータ受信スレッド
    start_pot_thread();

    // 制御コマンド処理スレッド
    start_ctrl_thread();

    // GUIからの位置指令受信スレッド
    start_udj1_thread();

    // 位置指令ログ記録スレッド
    start_logger_thread();

    // エンコーダデータ受信・記録スレッド
    start_encoder_logger_thread();


    std::cout
        << "[GW] All threads started. / "
        << "全ての通信スレッドを起動しました．"
        << std::endl;


    // ==========================================
    // 標準入力からの制御コマンド処理
    //
    // cmd、pot、finなどの入力を処理する．
    // ==========================================

    StdinWriter{}.Run();


    // ==========================================
    // 各種スレッドの終了処理
    // ==========================================

    std::cout
        << "[GW] Stopping threads. / "
        << "通信スレッドを終了します．"
        << std::endl;

    stop_pot_thread();
    stop_ctrl_thread();
    stop_udj1_thread();
    stop_logger_thread();
    stop_encoder_logger_thread();


    // ==========================================
    // CAN通信の終了処理
    // ==========================================

    std::cout
        << "[GW] Stopping CAN communication. / "
        << "CAN通信を終了します．"
        << std::endl;

    can_close();


    // ==========================================
    // ゲートウェイプログラムの正常終了
    // ==========================================

    std::cout
        << "[GW] Gateway stopped. / "
        << "ゲートウェイマイコンを終了しました．"
        << std::endl;

    return 0;
}
