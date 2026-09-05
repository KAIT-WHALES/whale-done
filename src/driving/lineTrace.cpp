#include "lineTrace.hpp"

namespace kait {

void LineTrace::inspection(RobotContext& ctx) {
    // 特に準備することもないので何もしない
}

void LineTrace::run(RobotContext& ctx) {
    double error = ctx.colorSensor.getReflection() - ctx.targetBrightness;
    double turn = pidController_.compute(error, ctx.deltaSec);
    ctx.motor.setPower(baseSpeed_ - turn, baseSpeed_ + turn);
}

}
