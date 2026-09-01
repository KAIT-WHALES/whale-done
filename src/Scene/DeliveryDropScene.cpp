#include "DeliveryDropScene.hpp"
#include "DrivingStep.hpp"
#include <cstdio>

namespace kait {

DeliveryDropScene::DeliveryDropScene(DeliveryPlan& plan,
                                     const DeliveryDropSceneConfig& config,
                                     const char* label)
    : plan_(plan),
      config_(config),
      label_(label),
      turnDriving_(config.zoneHeadingRad, config.turnPower),
      headingJudgement_(config.zoneHeadingRad, config.headingToleranceRad),
      carryDriving_(config.drivePower),
      releaseDriving_(-config.drivePower),
      distanceJudgement_(0.0),
      state_(State::TurningToZone),
      zoneDistanceMm_(0.0) {}

void DeliveryDropScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    state_ = State::TurningToZone;
    zoneDistanceMm_ = resolveZoneDistanceMm();

    setHeadingTarget(turnDriving_, headingJudgement_, config_.zoneHeadingRad);
    distanceJudgement_.setTargetDistance(zoneDistanceMm_);
    distanceJudgement_.reset();

    fprintf(ctx.device.fp, "[%s] onEnter: 色=%s%s, 運搬距離=%.1f mm\n",
            label_, toColorName(plan_.color()),
            plan_.identified() ? "" : "(判別失敗→デリバリー1点狙い)",
            zoneDistanceMm_);
}

double DeliveryDropScene::resolveZoneDistanceMm() const {
    if (!plan_.identified()) {
        // 色が読めなかった場合はどこかのゾーンに置いて1点を取りにいく
        return config_.fallbackZoneDistanceMm;
    }
    switch (plan_.color()) {
        case CourseColor::Red:    return config_.redZoneDistanceMm;
        case CourseColor::Blue:   return config_.blueZoneDistanceMm;
        case CourseColor::Yellow: return config_.yellowZoneDistanceMm;
        default:                  return config_.fallbackZoneDistanceMm;
    }
}

SceneStatus DeliveryDropScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::TurningToZone:
            if (driveUntil(turnDriving_, headingJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                distanceJudgement_.setTargetDistance(zoneDistanceMm_);
                distanceJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] ドロップゾーンへの旋回完了\n", label_);
                state_ = State::DrivingToZone;
            }
            return SceneStatus::Running;

        case State::DrivingToZone:
            if (driveUntil(carryDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                distanceJudgement_.setTargetDistance(config_.releaseDistanceMm);
                distanceJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] ドロップゾーンへの運搬完了\n", label_);
                state_ = State::Releasing;
            }
            return SceneStatus::Running;

        case State::Releasing:
            // 置いたあとに触れて倒すと0点になるため、後退して離れる
            if (driveUntil(releaseDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] ボトルから離脱完了\n", label_);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            return SceneStatus::Running;

        case State::Completed:
            return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

void DeliveryDropScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void DeliveryDropScene::reset() {
    state_ = State::TurningToZone;
    zoneDistanceMm_ = 0.0;
}

}  // namespace kait
