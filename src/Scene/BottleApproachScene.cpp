#include "BottleApproachScene.hpp"
#include "DrivingStep.hpp"
#include <cmath>
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

BottleApproachScene::BottleApproachScene(BottleDetection& detection,
                                         const BottleApproachSceneConfig& config,
                                         const char* label)
    : detection_(detection),
      label_(label),
      config_(config),
      turnDriving_(0.0, config_.turnPower),
      headingJudgement_(0.0, config_.headingToleranceRad),
      straightDriving_(config_.approachPower),
      catchJudgement_(config_.catchDistanceMm),
      state_(State::TurningToBottle),
      startHeadingRad_(0.0) {}

void BottleApproachScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    if (detection_.handled()) {
        // フォーク走査シーンが処理を引き受けたため、接近は実行しない
        fprintf(ctx.device.fp, "[%s] フォーク走査実行済みのためスキップ\n", label_);
        state_ = State::Skipped;
        return;
    }
    const auto& pos = ctx.odometry.getPosition();
    startHeadingRad_ = pos.heading;

    // ボトルの絶対座標を向く方位を求める。
    // オドメトリのx成分がY軸（前後）、y成分がX軸（左右）の移動量に対応する。
    const double dForwardMm = detection_.bottleOdomX() - pos.x;
    const double dSidewaysMm = detection_.bottleOdomY() - pos.y;
    const double targetHeading = std::atan2(dSidewaysMm, dForwardMm);

    fprintf(ctx.device.fp, "[%s] onEnter: dForward=%.1f mm, dSideways=%.1f mm, heading=%.2f->%.2f\n",
            label_, dForwardMm, dSidewaysMm, startHeadingRad_, targetHeading);

    setHeadingTarget(turnDriving_, headingJudgement_, targetHeading);
    catchJudgement_.reset();
    state_ = State::TurningToBottle;
}

SceneStatus BottleApproachScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::TurningToBottle:
            if (driveUntil(turnDriving_, headingJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] ボトル方向へ旋回完了\n", label_);
                state_ = State::Approaching;
            }
            return SceneStatus::Running;

        case State::Approaching:
            if (driveUntil(straightDriving_, catchJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] ボトルキャッチ（距離<=%.0fmm）\n",
                        label_, config_.catchDistanceMm);
                // 押し出し方向は必ず左（doc/sumo.md の絶対制約）
                setHeadingTarget(turnDriving_, headingJudgement_, kPi / 2.0);
                state_ = State::TurningToPush;
            }
            return SceneStatus::Running;

        case State::TurningToPush:
            if (driveUntil(turnDriving_, headingJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] 押し出し方向（左）へ旋回完了\n", label_);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            return SceneStatus::Running;

        case State::Completed:
            return SceneStatus::Done;
        case State::Skipped:
            return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

void BottleApproachScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void BottleApproachScene::reset() {
    state_ = State::TurningToBottle;
    catchJudgement_.reset();
}

}  // namespace kait
