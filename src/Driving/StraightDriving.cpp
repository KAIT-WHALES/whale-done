#include "StraightDriving.hpp"

namespace kait {

StraightDriving::StraightDriving(int power) : power_(power) {}

void StraightDriving::inspection(RobotContext& ctx) {
    // 直進走行に事前準備は不要
}

void StraightDriving::run(RobotContext& ctx) {
    // 左右同一パワーで直進する
    ctx.device.motor.setPower(power_, power_);
}

}  // namespace kait
