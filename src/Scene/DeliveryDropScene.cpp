#include "DeliveryDropScene.hpp"
#include "DrivingStep.hpp"
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

DeliveryDropScene::DeliveryDropScene(DeliveryPlan& plan,
                                     const DeliveryDropSceneConfig& config,
                                     const char* label)
    : plan_(plan),
      config_(config),
      label_(label),
      lineTrace_(config.lineTracePower),
      blueLineCount_(CourseColor::Blue, config.fallbackLineCount,
                     config.blueConsecutiveCount),
      turnDriving_(config.turnPower),
      turnJudgement_(config.zoneTurnDeg * kPi / 180.0),
      forwardDriving_(config.drivePower),
      backwardDriving_(-config.drivePower),
      distanceJudgement_(config.zoneEntryMm),
      lineJudgement_(),
      state_(State::CountingLines),
      targetLineCount_(config.fallbackLineCount) {}

int DeliveryDropScene::resolveTargetLineCount() const {
    if (!plan_.identified()) {
        return config_.fallbackLineCount;
    }
    switch (plan_.color()) {
        case CourseColor::Red:    return config_.redLineCount;
        case CourseColor::Blue:   return config_.blueLineCount;
        case CourseColor::Yellow: return config_.yellowLineCount;
        default:                  return config_.fallbackLineCount;
    }
}

int DeliveryDropScene::turnPowerFor(const RobotContext& ctx) const {
    // LコースとRコースは左右対称なので、ドロップゾーンへ曲がる向きが逆になる
    return ctx.calibration.isLeftCourse ? config_.turnPower : -config_.turnPower;
}

void DeliveryDropScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    state_ = State::CountingLines;
    targetLineCount_ = resolveTargetLineCount();

    blueLineCount_.setTargetCount(targetLineCount_);
    blueLineCount_.reset();
    lineTrace_.inspection(ctx);

    // ET相撲が同じ本数だけ戻れるように、何本目まで行ったかを引き継ぐ
    ctx.mission.deliveryBlueLineCount = targetLineCount_;
    ctx.mission.bottleColor = plan_.color();

    fprintf(ctx.device.fp, "[%s] onEnter: 色=%s%s → %d本目の青線で曲がる\n",
            label_, toColorName(plan_.color()),
            plan_.identified() ? "" : "(判別失敗→デリバリー1点狙い)",
            targetLineCount_);
}

SceneStatus DeliveryDropScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::CountingLines:
            // 青線を数えながらライントレースし、N本目に達したら曲がる
            if (driveUntil(lineTrace_, blueLineCount_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                turnDriving_ = TurnDriving(turnPowerFor(ctx));
                turnJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] %d本目の青線を検知 → 旋回\n",
                        label_, targetLineCount_);
                state_ = State::TurningToZone;
            }
            return SceneStatus::Running;

        case State::TurningToZone:
            if (driveUntil(turnDriving_, turnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                distanceJudgement_.setTargetDistance(config_.zoneEntryMm);
                distanceJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] ドロップゾーンへの旋回完了\n", label_);
                state_ = State::DrivingToZone;
            }
            return SceneStatus::Running;

        case State::DrivingToZone:
            if (driveUntil(forwardDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                // 線まで戻る場合も、見つからないときのために上限距離を入れておく
                distanceJudgement_.setTargetDistance(
                    config_.backUntilLine ? config_.maxReleaseBackMm : config_.releaseBackMm);
                distanceJudgement_.reset();
                lineJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] ドロップゾーン到着 → ボトルを置いて後退する\n", label_);
                state_ = State::Releasing;
            }
            return SceneStatus::Running;

        case State::Releasing: {
            // 置いたボトルに触れて倒すと0点になるので後退して離れる。
            // 行きと同じだけ戻らないと線から外れたまま次のシナリオへ渡ってしまうため、
            // 既定では黒線を検知するまで下がる。
            const bool reachedLine = config_.backUntilLine && lineJudgement_.judge(ctx);
            const bool reachedLimit = distanceJudgement_.judge(ctx);
            if (reachedLine || reachedLimit) {
                ctx.device.motor.setPower(0, 0);
                turnDriving_ = TurnDriving(-turnPowerFor(ctx));
                turnJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] ボトルから離脱（%s）→ 向きを戻す\n",
                        label_, reachedLine ? "線を検知" : "上限距離");
                state_ = State::TurningBack;
                return SceneStatus::Running;
            }
            backwardDriving_.run(ctx);
            return SceneStatus::Running;
        }

        case State::TurningBack:
            // ライントレースへ復帰できる向きに戻す
            if (driveUntil(turnDriving_, turnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] 復帰完了\n", label_);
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
    state_ = State::CountingLines;
    targetLineCount_ = config_.fallbackLineCount;
    blueLineCount_.reset();
    turnJudgement_.reset();
    distanceJudgement_.reset();
    lineJudgement_.reset();
}

}  // namespace kait
