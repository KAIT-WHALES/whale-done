#include "ArmHomingScene.hpp"
#include <cstdlib>
#include <cstdio>

namespace kait {

ArmHomingScene::ArmHomingScene(const ArmHomingSceneConfig& config, const char* label)
    : config_(config),
      label_(label),
      startSec_(0.0),
      started_(false),
      skip_(false),
      lastAngle_(0),
      stableStartSec_(0.0),
      haveLastAngle_(false) {}

void ArmHomingScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    started_ = false;
    haveLastAngle_ = false;
    // 未搭載（nullptr）でも、挿さっていない（hasError）でもスキップする
    skip_ = (ctx.device.armMotor == nullptr) || !ctx.device.armMotor->isConnected();
    if (skip_) {
        fprintf(ctx.device.fp, "[%s] アームが見つからないためスキップ\n", label_);
        return;
    }
    fprintf(ctx.device.fp, "[%s] onEnter: 機械的な下限まで下げて基準を取り直す\n", label_);
}

SceneStatus ArmHomingScene::tick(RobotContext& ctx) {
    if (skip_) {
        return SceneStatus::Done;
    }

    if (!started_) {
        startSec_ = ctx.elapsedSec;
        started_ = true;
    }

    ArmMotor& arm = *ctx.device.armMotor;
    const int32_t angle = arm.getAngle();

    if (!haveLastAngle_) {
        lastAngle_ = angle;
        stableStartSec_ = ctx.elapsedSec;
        haveLastAngle_ = true;
    } else if (std::abs(static_cast<long>(angle - lastAngle_)) > config_.stallEncoderTolerance) {
        // まだ動いているので基準を更新する
        lastAngle_ = angle;
        stableStartSec_ = ctx.elapsedSec;
    }

    const bool stalled = (ctx.elapsedSec - stableStartSec_) >= config_.stallTimeSec;
    const bool timedOut = (ctx.elapsedSec - startSec_) >= config_.timeoutSec;

    if (stalled || timedOut) {
        arm.hold();
        arm.resetAngle();
        fprintf(ctx.device.fp, "[%s] %s → 現在位置を0度にリセット\n",
                label_, stalled ? "機械的な下限を検出" : "タイムアウト");
        return SceneStatus::Done;
    }

    // 下げる方向（ポートCは正の値で上がるので、下げるには負）
    arm.setPower(-config_.power);
    return SceneStatus::Running;
}

void ArmHomingScene::onExit(RobotContext& ctx) {
    if (ctx.device.armMotor != nullptr) {
        ctx.device.armMotor->hold();
    }
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void ArmHomingScene::reset() {
    started_ = false;
    haveLastAngle_ = false;
    skip_ = false;
}

}  // namespace kait
