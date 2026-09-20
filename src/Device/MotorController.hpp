#pragma once
#include <libcpp/spike/Motor.h>
#include <cstdint>

namespace kait {

class MotorController {
public:
    MotorController();
    void setPower(int rightPower, int leftPower);
    void setArmPower(int power);
    // アームをいまの角度で保持する（pbio の位置制御。毎周期呼ばなくても保ち続ける）
    void holdArm();
    // アームのエンコーダ値を現在位置を0度としてリセットする
    void resetArmEncoder();
    int32_t getLeftEncoder();
    int32_t getRightEncoder();
    int32_t getArmEncoder();

private:
    spikeapi::Motor rightMotor;
    spikeapi::Motor leftMotor;
    spikeapi::Motor ArmMotor;
};

}  // namespace kait
