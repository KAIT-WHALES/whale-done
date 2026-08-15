#include "BottleApproachScene.hpp"
#include "DrivingStep.hpp"
#include <cmath>
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

BottleApproachScene::BottleApproachScene(BottleDetection& detection,
                                         double headingToleranceRad,
                                         int turnPower,
                                         int approachPower,
                                         double minMoveDistanceMm,
                                         const char* label)
    : detection_(detection),
      label_(label),
      minMoveDistanceMm_(minMoveDistanceMm),
      turnDriving_(0.0, turnPower),
      headingJudgement_(0.0, headingToleranceRad),
      straightDriving_(approachPower),
      distanceJudgement_(0.0),
      state_(State::TurningToY),
      dSidewaysMm_(0.0) {}

void BottleApproachScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    const auto& pos = ctx.odometry.getPosition();

    // Y軸方向（前後、heading=0基準）の移動量
    double dForwardMm = detection_.bottleOdomX - pos.x;
    // X軸方向（左右）の移動量。手順5の制約により、こちらは最後に移動する。
    dSidewaysMm_ = detection_.bottleOdomY - pos.y;

    fprintf(ctx.device.fp, "[%s] onEnter: dForward=%.1f mm, dSideways=%.1f mm\n",
            label_, dForwardMm, dSidewaysMm_);

    if (std::abs(dForwardMm) < minMoveDistanceMm_) {
        // Y軸方向の移動が不要な場合はX軸方向の旋回から開始する
        beginTurnToX(ctx);
        return;
    }

    double targetHeading = (dForwardMm >= 0.0) ? 0.0 : kPi;
    setHeadingTarget(turnDriving_, headingJudgement_, targetHeading);
    distanceJudgement_.setTargetDistance(std::abs(dForwardMm));
    state_ = State::TurningToY;
}

SceneStatus BottleApproachScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::TurningToY:
            if (driveUntil(turnDriving_, headingJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                distanceJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] Y軸方向旋回完了\n", label_);
                state_ = State::ApproachingY;
            }
            return SceneStatus::Running;

        case State::ApproachingY:
            if (driveUntil(straightDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] Y軸方向移動完了\n", label_);
                beginTurnToX(ctx);
            }
            return SceneStatus::Running;

        case State::TurningToX:
            if (driveUntil(turnDriving_, headingJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] X軸方向旋回完了\n", label_);
                if (std::abs(dSidewaysMm_) < minMoveDistanceMm_) {
                    state_ = State::Completed;
                    return SceneStatus::Done;
                }
                distanceJudgement_.setTargetDistance(std::abs(dSidewaysMm_));
                distanceJudgement_.reset();
                state_ = State::ApproachingX;
            }
            return SceneStatus::Running;

        case State::ApproachingX:
            if (driveUntil(straightDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] X軸方向移動完了 → 接近完了\n", label_);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            return SceneStatus::Running;

        case State::Completed:
            return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

void BottleApproachScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void BottleApproachScene::reset() {
    state_ = State::TurningToY;
}

void BottleApproachScene::beginTurnToX(RobotContext& ctx) {
    // ボトルへの方向がそのまま押し出し方向（左）になる
    double targetHeading = (dSidewaysMm_ >= 0.0) ? (kPi / 2.0) : (-kPi / 2.0);
    setHeadingTarget(turnDriving_, headingJudgement_, targetHeading);
    state_ = State::TurningToX;
}

}  // namespace kait
