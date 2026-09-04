#include "StraightDriving.hpp"
#include "../Calculation/MotionLimits.hpp"

namespace kait {

StraightDriving::StraightDriving(int power) : power_(power) {}

void StraightDriving::inspection(RobotContext& ctx) {
    // 直進走行に事前準備は不要
}

void StraightDriving::run(RobotContext& ctx) {
    // 左右同一パワーで直進する。
    // 設定が低すぎると動き出せないので下限まで底上げする
    const int power = applyMinPower(power_, kMinStraightPower);
    ctx.device.motor.setPower(power, power);
}

}  // namespace kait
