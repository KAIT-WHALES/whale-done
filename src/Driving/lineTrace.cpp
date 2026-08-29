#include "lineTrace.hpp"

namespace kait {

LineTrace::LineTrace(int baseSpeed, double kp, double ki, double kd)
    : baseSpeed_(baseSpeed), pidController_(kp, ki, kd) {}

void LineTrace::reset(RobotContext& ctx) {
    (void)ctx;
    // PIDの積分値・前回偏差をシーン跨ぎで持ち越さないようにする
    pidController_.reset();
}

void LineTrace::run(RobotContext& ctx) {
    // カラーセンサの反射光と目標輝度の偏差からPID制御量を算出する
    double error = ctx.device.colorSensor.getReflection() - ctx.calibration.targetBrightness;
    double turn = pidController_.compute(error, ctx.deltaSec);
    ctx.device.motor.setPower(baseSpeed_ - turn, baseSpeed_ + turn);
}

}  // namespace kait
