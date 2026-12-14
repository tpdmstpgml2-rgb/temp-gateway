
#include "calibration_monitor.h"

#include <iostream>
#include <cstdlib>


using Result = CalibrationResult;


// ==========================================
// テスト結果の確認
// ==========================================

void expect(
    const char* name,
    Result actual,
    Result expected
) {

    if (actual != expected) {

        std::cerr
            << "[FAIL] "
            << name
            << std::endl;

        std::exit(1);
    }

    std::cout
        << "[PASS] "
        << name
        << std::endl;
}


// ==========================================
// キャリブレーション監視の単体テスト
//
// 実際のCAN通信およびモータ駆動は行わない。
// ==========================================

int main() {

    CalibrationMonitor monitor;


    // ======================================
    // Test 1：正常終了
    // ======================================

    monitor.start(1000);

    expect(
        "Normal: motor calibration",
        monitor.update(
            true, 0, 4, 0, 1100, 1100
        ),
        Result::RUNNING
    );

    expect(
        "Normal: encoder calibration",
        monitor.update(
            true, 0, 7, 0, 1200, 1200
        ),
        Result::RUNNING
    );

    expect(
        "Normal: completed",
        monitor.update(
            true, 0, 1, 0, 1300, 1300
        ),
        Result::SUCCESS
    );


    // ======================================
    // Test 2：ODriveエラー
    // ======================================

    monitor.start(1000);

    monitor.update(
        true, 0, 4, 0, 1100, 1100
    );

    expect(
        "Axis error",
        monitor.update(
            true, 256, 1, 0, 1200, 1200
        ),
        Result::AXIS_ERROR
    );


    // ======================================
    // Test 3：Heartbeat通信途絶
    // ======================================

    monitor.start(1000);

    monitor.update(
        true, 0, 4, 0, 1100, 1100
    );

    expect(
        "Heartbeat timeout",
        monitor.update(
            true, 0, 4, 0, 1100, 1601
        ),
        Result::HEARTBEAT_TIMEOUT
    );


    // ======================================
    // Test 4：開始タイムアウト
    // ======================================

    monitor.start(1000);

    expect(
        "Start timeout",
        monitor.update(
            true, 0, 1, 0, 4000, 4000
        ),
        Result::START_TIMEOUT
    );


    // ======================================
    // Test 5：全体タイムアウト
    // ======================================

    monitor.start(1000);

    monitor.update(
        true, 0, 4, 0, 1100, 1100
    );

    expect(
        "Total timeout",
        monitor.update(
            true, 0, 4, 0, 61000, 61000
        ),
        Result::TOTAL_TIMEOUT
    );


    // ======================================
    // Test 6：処理結果異常
    // ======================================

    monitor.start(1000);

    monitor.update(
        true, 0, 4, 0, 1100, 1100
    );

    expect(
        "Procedure failed",
        monitor.update(
            true, 0, 1, 1, 1200, 1200
        ),
        Result::PROCEDURE_FAILED
    );


    // ======================================
    // Test 7：想定外の状態
    // ======================================

    monitor.start(1000);

    expect(
        "Unexpected state",
        monitor.update(
            true, 0, 8, 0, 1100, 1100
        ),
        Result::UNEXPECTED_STATE
    );


    // ======================================
    // Test 8：監視開始前のHeartbeat
    // ======================================

    monitor.start(1000);

    expect(
        "Old heartbeat",
        monitor.update(
            true, 0, 4, 0, 999, 1001
        ),
        Result::WAITING
    );


    // ======================================
    // Test 9：Heartbeat重複受信
    // ======================================

    monitor.start(1000);

    monitor.update(
        true, 0, 4, 0, 1100, 1100
    );

    expect(
        "Duplicate heartbeat",
        monitor.update(
            true, 0, 1, 0, 1100, 1100
        ),
        Result::RUNNING
    );


    // ======================================
    // Test 10：IDLE状態の誤判定防止
    // ======================================

    monitor.start(1000);

    expect(
        "Idle without calibration",
        monitor.update(
            true, 0, 1, 0, 1100, 1100
        ),
        Result::WAITING
    );


    // ======================================
    // 全テスト終了
    // ======================================

    std::cout
        << "\n===================================="
        << std::endl;

    std::cout
        << "All calibration tests passed."
        << std::endl;

    std::cout
        << "===================================="
        << std::endl;

    return 0;
}
