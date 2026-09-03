#include "HeadingResetScene.hpp"
#include <cmath>
#include <cstdio>

namespace kait {

HeadingResetScene::HeadingResetScene(const HeadingResetSceneConfig& config,
                                     const char* label)
    : config_(config),
      label_(label),
      lineTrace_(config.baseSpeed, config.kp, config.ki, config.kd),
      startSec_(0.0),
      started_(false),
      stableTicks_(0) {}

void HeadingResetScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    reset();
    lineTrace_.inspection(ctx);
    fprintf(ctx.device.fp, "[%s] onEnter: 線に沿って安定したらheadingを0に直す\n", label_);
}

SceneStatus HeadingResetScene::tick(RobotContext& ctx) {
    if (!started_) {
        startSec_ = ctx.elapsedSec;
        started_ = true;
    }

    lineTrace_.run(ctx);

    // 旋回操作量が小さいまま続いていれば、線の縁に乗って平行に走れている
    if (std::abs(lineTrace_.lastTurn()) <= config_.turnThreshold) {
        ++stableTicks_;
    } else {
        stableTicks_ = 0;
    }

    if (stableTicks_ >= config_.requiredStableTicks) {
        ctx.device.motor.setPower(0, 0);
        ctx.device.gyroSensor.resetHeading();
        ctx.odometry.reset();
        fprintf(ctx.device.fp, "[%s] 線と平行とみなしてheadingを0にした\n", label_);
        return SceneStatus::Done;
    }

    // 落ち着かないまま時間切れになったら、リセットせずに先へ進む
    if ((ctx.elapsedSec - startSec_) >= config_.timeoutSec) {
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[%s] %.1f秒で安定せず、リセットせずに次へ\n",
                label_, config_.timeoutSec);
        return SceneStatus::Done;
    }

    return SceneStatus::Running;
}

void HeadingResetScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void HeadingResetScene::reset() {
    started_ = false;
    stableTicks_ = 0;
    startSec_ = 0.0;
}

}  // namespace kait
