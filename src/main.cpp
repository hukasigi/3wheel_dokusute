#include "PS4Controller.h"
#include "drive-system.hpp"
#include "localization.hpp"
#include "nnct/interfaces/interfaces.hpp"
#include "swerve-drive.hpp"
#include <Arduino.h>

// DIR PWM limit(上から) ロボマス
// 23  22　36            1
// 21  19  39            2
// 18  17  45            4

// モーター、エンコーダ、リミットスイッチの初期化
nnct::interfaces::Motor              steer_motor_1(23, 22, 0);
nnct::interfaces::RobomasMotor       drive_motor_1(0x01);
nnct::interfaces::IncrementalEncoder steer_encoder_1(27, 14);
nnct::interfaces::LimitSwitch        limit_switch_1(36);

nnct::interfaces::Motor              steer_motor_2(21, 19, 1);
nnct::interfaces::RobomasMotor       drive_motor_2(0x02);
nnct::interfaces::IncrementalEncoder steer_encoder_2(25, 26);
nnct::interfaces::LimitSwitch        limit_switch_2(39);

nnct::interfaces::Motor              steer_motor_3(18, 17, 2);
nnct::interfaces::RobomasMotor       drive_motor_3(0x03);
nnct::interfaces::IncrementalEncoder steer_encoder_3(32, 33);
nnct::interfaces::LimitSwitch        limit_switch_3(34);

// nnct::interfaces::IncrementalEncoder pos_encoder1;
// nnct::interfaces::IncrementalEncoder pos_encoder2;
// nnct::interfaces::IncrementalEncoder pos_encoder3;

// 3輪スターブドライブモジュール
SwerveDrive swerve_wheel_1(limit_switch_1, steer_motor_1, drive_motor_1, steer_encoder_1);
SwerveDrive swerve_wheel_2(limit_switch_2, steer_motor_2, drive_motor_2, steer_encoder_2);
SwerveDrive swerve_wheel_3(limit_switch_3, steer_motor_3, drive_motor_3, steer_encoder_3);

// オドメトリー（位置推定）システム
// Odometry odometry(pos_encoder1, pos_encoder2, pos_encoder3);

// ドライブシステムの統合制御
DriveSystem drive_system(swerve_wheel_1, swerve_wheel_2, swerve_wheel_3);

// 時間管理用
unsigned long last_update_time = 0;

// ============================================================================
// セットアップ / Setup
// ============================================================================
void setup() {
    Serial.begin(115200);

    // ドライブシステムの初期化と準備
    if (!drive_system.begin()) {
        Serial.println("ERROR: Drive system initialization failed!");
        while (1) {
            delay(1000);
        }
    }

    PS4.begin("00:02:5b:00:a5:ac");

    Serial.println("Drive system ready!");
    last_update_time = millis();
}

// ============================================================================
// ループ / Main Loop
// ============================================================================
void loop() {
    unsigned long current_time = millis();
    double        dt           = (current_time - last_update_time) / 1000.0; // Convert to seconds
    last_update_time           = current_time;

    // 時間が異常な場合はスキップ
    if (dt <= 0.0 || dt > 1.0) {
        return;
    }

    if (!PS4.isConnected()) {
        drive_system.update(0.0, 0.0, 0.0, dt);
        delay(10);
        // return;
    }

    // =========================================================================
    // 例1: 手動速度制御 (Manual Velocity Control)
    // =========================================================================

    int vx = -PS4.RStickX();
    int vy = PS4.RStickY();
    drive_system.update(vx, vy, 0.0, dt);

    // // =========================================================================
    // // 例2: 全方向移動 (Omnidirectional Movement)
    // // =========================================================================
    // // 時間に基づいて異なる方向に移動
    // // Move in different directions based on time
    // double vx    = 300.0 * cos(2.0 * M_PI * current_time / 10000.0); // 10秒周期
    // double vy    = 300.0 * sin(2.0 * M_PI * current_time / 10000.0); // 10 second period
    // double omega = 0.0;
    // // drive_system.update(vx, vy, omega, dt);

    // // =========================================================================
    // // 例3: 位置制御 (Pose Control)
    // // =========================================================================
    // // 目標位置を設定
    // static bool          target_set  = false;
    // static unsigned long target_time = 0;

    // if (!target_set && current_time - target_time > 5000) {
    //     // 5秒ごとに新しい目標位置を設定
    //     // Set a new target position every 5 seconds
    //     Position target;
    //     target.x   = 500.0 * (random(2) ? 1 : -1);       // ±500mm
    //     target.y   = 500.0 * (random(2) ? 1 : -1);       // ±500mm
    //     target.yaw = (random(360) - 180) * M_PI / 180.0; // Random yaw angle

    //     drive_system.setTargetPose(target);
    //     target_set  = true;
    //     target_time = current_time;

    //     Serial.print("Target Pose Set: X=");
    //     Serial.print(target.x);
    //     Serial.print("mm, Y=");
    //     Serial.print(target.y);
    //     Serial.print("mm, Yaw=");
    //     Serial.print(target.yaw * 180.0 / M_PI);
    //     Serial.println("°");
    // }

    // // 位置制御の更新
    // if (drive_system.hasTargetPose()) {
    //     drive_system.update(dt);
    // }

    // // 目標に到達したかチェック
    // Position current_pos = drive_system.get_position();
    // if (current_time - target_time > 10000) {
    //     // 10秒経過したら次の目標に切り替え
    //     target_set = false;
    // }

    // // =========================================================================
    // // テレメトリー出力 (Telemetry Output)
    // // =========================================================================
    // static unsigned long last_telemetry_time = 0;
    // if (current_time - last_telemetry_time > 500) { // 500ms ごとに出力
    //     Position pos = drive_system.get_position();
    //     Position vel = drive_system.get_velocity();

    //     Serial.print("Position: X=");
    //     Serial.print(pos.x, 1);
    //     Serial.print("mm, Y=");
    //     Serial.print(pos.y, 1);
    //     Serial.print("mm, Yaw=");
    //     Serial.print(pos.yaw * 180.0 / M_PI, 1);
    //     Serial.println("°");

    //     Serial.print("Velocity: VX=");
    //     Serial.print(vel.x, 1);
    //     Serial.print("mm/s, VY=");
    //     Serial.print(vel.y, 1);
    //     Serial.print("mm/s, Omega=");
    //     Serial.print(vel.yaw, 3);
    //     Serial.println("rad/s");

    //     if (drive_system.hasTargetPose()) {
    //         Serial.println("Target pose control active");
    //     }

    //     Serial.println("---");
    //     last_telemetry_time = current_time;
    // }
}

// ============================================================================
// ユーティリティー関数 / Utility Functions
// ============================================================================

/**
 * 簡易的なシリアルコマンド処理
 * Simple serial command processing
 * コマンド形式: "vx vy omega" (mm/s, mm/s, rad/s)
 * または "pos x y yaw" (mm, mm, rad)
 */
// void processSerialCommand() {
//     if (Serial.available()) {
//         String cmd = Serial.readStringUntil('\n');
//         cmd.trim();

//         if (cmd.startsWith("vx")) {
//             // 手動速度制御コマンド
//             float vx, vy, omega;
//             if (sscanf(cmd.c_str(), "vx %f %f %f", &vx, &vy, &omega) == 3) {
//                 drive_system.update(vx, vy, omega, 0.02);
//                 Serial.println("Velocity command accepted");
//             }
//         } else if (cmd.startsWith("pos")) {
//             // 位置制御コマンド
//             float x, y, yaw;
//             if (sscanf(cmd.c_str(), "pos %f %f %f", &x, &y, &yaw) == 3) {
//                 Position target = {x, y, yaw * M_PI / 180.0};
//                 drive_system.setTargetPose(target);
//                 Serial.println("Position command accepted");
//             }
//         } else if (cmd == "stop") {
//             drive_system.clearTargetPose();
//             drive_system.update(0.0, 0.0, 0.0, 0.02);
//             Serial.println("Stop command");
//         } else if (cmd == "status") {
//             Position pos = drive_system.get_position();
//             Serial.print("Current Position: (");
//             Serial.print(pos.x);
//             Serial.print(", ");
//             Serial.print(pos.y);
//             Serial.print(", ");
//             Serial.print(pos.yaw);
//             Serial.println(")");
//         }
//     }
// }