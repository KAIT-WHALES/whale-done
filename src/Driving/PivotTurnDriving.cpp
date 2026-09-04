#include "PivotTurnDriving.hpp"
#include "../Calculation/MotionLimits.hpp"

namespace kait {

PivotTurnDriving::PivotTurnDriving(int turnPower) : turnPower_(turnPower) {}

void PivotTurnDriving::inspection(RobotContext& ctx) {
    // 軸足旋回に事前準備は不要
}

void PivotTurnDriving::run(RobotContext& ctx) {
    // setPower(右, 左)。片側を0にして、もう片側だけ回す。
    // 片輪だけで機体を回すので、こちらも下限まで底上げする
    const int power = applyMinPower(turnPower_, kMinTurnPower);
    if (power >= 0) {
        ctx.device.motor.setPower(power, 0);   // 左車輪が軸
    } else {
        ctx.device.motor.setPower(0, -power);  // 右車輪が軸
    }
}

void PivotTurnDriving::setTurnPower(int turnPower) {
    turnPower_ = turnPower;
}

}  // namespace kait
