#pragma once

#include <Arduino.h>

using pin_t     = uint8_t;
using ch_t      = uint8_t;
using dc_duty_t = int16_t;

class Motor {
    public:
        Motor(pin_t DIR, pin_t PWM, ch_t motor_ch);
        void setDuty(int8_t sign, dc_duty_t duty);
        void Stop();

    private:
        pin_t DIR_PIN;
        pin_t PWM_PIN;
        ch_t  MOTOR_CH;

        static constexpr uint32_t PWM_FREQ       = 20000;
        static constexpr uint8_t  PWM_RESOLUTION = 8;
};

Motor::Motor(pin_t DIR, pin_t PWM, ch_t motor_ch) : DIR_PIN(DIR), PWM_PIN(PWM), MOTOR_CH(motor_ch) {
    pinMode(DIR_PIN, OUTPUT);

    ledcSetup(MOTOR_CH, 20000, 8);

    ledcAttachPin(PWM_PIN, MOTOR_CH);

    ledcWrite(MOTOR_CH, 0);
}

// sign はモータの配線や取り付け向きの補正
void Motor::setDuty(int8_t sign, dc_duty_t duty) {
    const int16_t power = static_cast<int16_t>(duty) * sign;

    digitalWrite(DIR_PIN, power > 0 ? HIGH : LOW);

    const uint8_t output = static_cast<uint8_t>(abs(power));

    ledcWrite(MOTOR_CH, output);
}

void Motor::Stop() {
    setDuty(1, 0);
}

/*
#include "Motor.h"
#include "RobomasMotor.h"
#include <Arduino.h>
#include <array>
#include <cmath>

// TODO:ロボマスのID変更
/*左回り
DIR PWM limit(上から) ロボマス
23  22　36            1
21  19  39            2
18  17  45            4

// ====== CAN設定（基板に合わせて変更）======
constexpr int CAN_RX_PIN = 4;
constexpr int CAN_TX_PIN = 5;

// ====== 物理パラメータ ======
constexpr double                ROBOT_TO_WHEEL_RADIUS_MM = 210.0;
constexpr std::array<double, 3> MOUNT_ANGLE_DEG          = {135.0, 225.0, 0.0};

// ====== ハード実体 ======
Motor steer1(23, 22, 0);
Motor steer2(21, 19, 1);
Motor steer3(18, 17, 2);

RobomasMotor drive1(1); // ID=1
RobomasMotor drive2(2); // ID=2
RobomasMotor drive4(4); // ID=4

RobomasCAN canBus(CAN_RX_PIN, CAN_TX_PIN);

// ====== 制御状態 ======
std::array<Motor*, 3>        steerMotors = {&steer1, &steer2, &steer3};
std::array<RobomasMotor*, 3> driveMotors = {&drive1, &drive2, &drive4};
std::array<uint8_t, 3>       limitPins   = {36, 39, 45};

// エンコーダが無いので簡易推定角を保持（実機では実角度に置換推奨）
std::array<double, 3> estSteerDeg = {0.0, 0.0, 0.0};

void setup() {}

void loop() {
    steer1.setDuty(1, 200);
    steer2.setDuty(1, 200);
    steer3.setDuty(1, 200);
    delay(5000);
    steer1.setDuty(1, -200);
    steer2.setDuty(1, -200);
    steer3.setDuty(1, -200);
    delay(5000);
}

*/