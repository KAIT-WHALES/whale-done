#include "SumoReleaseScene.hpp"
#include "DrivingStep.hpp"
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

SumoReleaseScene::SumoReleaseScene(const SumoReleaseSceneConfig& config,
                                   const char* label)
    : config_(config),
      label_(label),
      forwardDriving_(config.overrunPower),
      backwardDriving_(-config.releaseBackPower),
      distanceJudgement_(config.overrunMm),
      pivotDriving_(config.pivotPower),
      lineJudgement_(),
      pivotLimitJudgement_(config.maxAngleDeg * kPi / 180.0),
      state_(State::Overrun) {}

void SumoReleaseScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    state_ = State::Overrun;
    distanceJudgement_.setTargetDistance(config_.overrunMm);
    distanceJudgement_.reset();
    fprintf(ctx.device.fp, "[%s] onEnter: 少し進んで離脱する\n", label_);
}

SceneStatus SumoReleaseScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::Overrun:
            // 土俵の外までボトルを送り切る
            if (driveUntil(forwardDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                distanceJudgement_.setTargetDistance(config_.releaseBackMm);
                distanceJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] 進み切った → バックしてボトルを離す\n", label_);
                state_ = State::ReleaseBack;
            }
            return SceneStatus::Running;

        case State::ReleaseBack:
            // アームは動かさない。下がることでボトルが外れる
            if (driveUntil(backwardDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                lineJudgement_.reset();
                pivotLimitJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] ボトルを離した → 軸足旋回でライン復帰\n", label_);
                state_ = State::Recovering;
            }
            return SceneStatus::Running;

        case State::Recovering: {
            // 黒線を再検知したら復帰完了。相撲シナリオはここで終わる
            if (lineJudgement_.judge(ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] ライン復帰完了\n", label_);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            // 回り切っても線が見つからないときは、止まらずに先へ進める
            if (pivotLimitJudgement_.judge(ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] %.0f度回っても線に戻れず、打ち切って次へ\n",
                        label_, config_.maxAngleDeg);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            pivotDriving_.run(ctx);
            return SceneStatus::Running;
        }

        case State::Completed:
            return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

void SumoReleaseScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void SumoReleaseScene::reset() {
    state_ = State::Overrun;
    distanceJudgement_.reset();
    lineJudgement_.reset();
    pivotLimitJudgement_.reset();
}

}  // namespace kait
