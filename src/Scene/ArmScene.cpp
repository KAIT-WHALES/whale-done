#include "ArmScene.hpp"
#include <cstdlib>
#include <cstdio>

namespace kait {

ArmScene::ArmScene(const ArmSceneConfig& config, const char* label)
    : config_(config),
      label_(label),
      startSec_(0.0),
      started_(false),
      skip_(false) {}

void ArmScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    started_ = false;
    // アーム未搭載ならこのシーンは何もしない
    // 未搭載（nullptr）でも、挿さっていない（hasError）でもスキップする
    skip_ = (ctx.device.armMotor == nullptr) || !ctx.device.armMotor->isConnected();
    if (skip_) {
        fprintf(ctx.device.fp, "[%s] アームが見つからないためスキップ\n", label_);
        return;
    }
    fprintf(ctx.device.fp, "[%s] onEnter: 目標=%ld deg\n",
            label_, static_cast<long>(config_.targetAngleDeg));
}

SceneStatus ArmScene::tick(RobotContext& ctx) {
    if (skip_) {
        return SceneStatus::Done;
    }

    if (!started_) {
        startSec_ = ctx.elapsedSec;
        started_ = true;
    }

    ArmMotor& arm = *ctx.device.armMotor;
    const int32_t diff = config_.targetAngleDeg - arm.getAngle();

    if (std::abs(static_cast<long>(diff)) <= config_.toleranceDeg) {
        arm.hold();
        return SceneStatus::Done;
    }

    // 届かないまま時間切れになったら、その位置で保持して先へ進む。
    // ここで止まるとシナリオ全体が進まなくなるため。
    if ((ctx.elapsedSec - startSec_) >= config_.timeoutSec) {
        arm.hold();
        fprintf(ctx.device.fp, "[%s] タイムアウト: 残り%ld deg\n",
                label_, static_cast<long>(diff));
        return SceneStatus::Done;
    }

    // 目標に近づくほど弱め、ただし向きごとの最低出力までは底上げする
    arm.setPower(armPower(static_cast<double>(diff), config_.power, config_.control));
    return SceneStatus::Running;
}

void ArmScene::onExit(RobotContext& ctx) {
    if (ctx.device.armMotor != nullptr) {
        ctx.device.armMotor->hold();
    }
    if (skip_ || ctx.device.armMotor == nullptr) {
        fprintf(ctx.device.fp, "[%s] onExit\n", label_);
        return;
    }
    // 下げ切れているかを目で確かめられるように、実際の到達角を出す
    fprintf(ctx.device.fp, "[%s] onExit: 目標=%ld deg / 実際=%ld deg\n",
            label_, static_cast<long>(config_.targetAngleDeg),
            static_cast<long>(ctx.device.armMotor->getAngle()));
}

void ArmScene::reset() {
    started_ = false;
    skip_ = false;
}

}  // namespace kait
