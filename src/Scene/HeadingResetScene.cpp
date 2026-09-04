#include "HeadingResetScene.hpp"
#include "DrivingStep.hpp"
#include <cstdio>

namespace kait {

HeadingResetScene::HeadingResetScene(const HeadingResetSceneConfig& config,
                                     const char* label)
    : config_(config),
      label_(label),
      lineTrace_(config.baseSpeed, config.kp, config.ki, config.kd),
      distanceJudgement_(config.distanceMm) {}

void HeadingResetScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    reset();
    lineTrace_.inspection(ctx);
    fprintf(ctx.device.fp, "[%s] onEnter: ライントレースで%.0fmm進んで線と平行にする\n",
            label_, config_.distanceMm);
}

SceneStatus HeadingResetScene::tick(RobotContext& ctx) {
    if (driveUntil(lineTrace_, distanceJudgement_, ctx)) {
        ctx.device.motor.setPower(0, 0);
        ctx.device.gyroSensor.resetHeading();
        ctx.odometry.reset();
        fprintf(ctx.device.fp, "[%s] %.0fmm進んだので線と平行とみなしてheadingを0にした\n",
                label_, config_.distanceMm);
        return SceneStatus::Done;
    }
    return SceneStatus::Running;
}

void HeadingResetScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void HeadingResetScene::reset() {
    distanceJudgement_.reset();
}

}  // namespace kait
