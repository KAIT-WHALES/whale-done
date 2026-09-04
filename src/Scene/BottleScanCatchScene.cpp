#include "BottleScanCatchScene.hpp"
#include "DrivingStep.hpp"
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

BottleScanCatchScene::BottleScanCatchScene(BottleDetection& detection,
                                           const BottleScanCatchSceneConfig& config,
                                           const char* label)
    : detection_(detection),
      label_(label),
      config_(config),
      scanDriving_(-config_.scanTurnPower),  // 負値を渡して左旋回にする
      approachDriving_(config_.approachPower),
      pushTurnDriving_(0.0, config_.turnPower),
      maxAngleJudgement_(config_.scanMaxAngleRad),
      nearMaxAngleJudgement_(config_.scanMaxAngleRad - config_.lineIgnoreMarginRad),
      lineAbortArmJudgement_(20.0 * kPi / 180.0),  // 開始ラインを外すまで約20度は無視する
      detectJudgement_(config_.bottleDetectionThresholdMm, config_.detectRequiredConsecutive),
      catchJudgement_(config_.catchDistanceMm, 1),
      pushHeadingJudgement_(0.0, config_.headingToleranceRad),
      lineAbortArmed_(false),
      state_(State::Scanning) {}

void BottleScanCatchScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    reset();
    scanDriving_.inspection(ctx);
    fprintf(ctx.device.fp,
            "[%s] onEnter: 左旋回しながらTRAWで探索（最大%.1f度、しきい値%dmm）\n",
            label_, config_.scanMaxAngleRad * 180.0 / kPi,
            static_cast<int>(config_.bottleDetectionThresholdMm));
}

SceneStatus BottleScanCatchScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::Scanning:      return tickScanning(ctx);
        case State::Approaching:   return tickApproaching(ctx);
        case State::TurningToPush: return tickTurningToPush(ctx);
        case State::Completed:     return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

SceneStatus BottleScanCatchScene::tickScanning(RobotContext& ctx) {
    if (shouldAbortByLine(ctx)) {
        ctx.device.motor.setPower(0, 0);
        detection_.setFound(false);
        fprintf(ctx.device.fp, "[%s] 黒線検知のため探索終了（未発見）\n", label_);
        state_ = State::Completed;
        return SceneStatus::Done;
    }

    if (detectJudgement_.judge(ctx)) {
        ctx.device.motor.setPower(0, 0);
        detection_.setFound(true);
        fprintf(ctx.device.fp, "[%s] ボトル検知、直進してキャッチへ\n", label_);
        catchJudgement_.reset();
        approachDriving_.inspection(ctx);
        state_ = State::Approaching;
        return SceneStatus::Running;
    }

    if (maxAngleJudgement_.judge(ctx)) {
        ctx.device.motor.setPower(0, 0);
        detection_.setFound(false);
        fprintf(ctx.device.fp, "[%s] 最大旋回角に到達（未発見）\n", label_);
        state_ = State::Completed;
        return SceneStatus::Done;
    }

    scanDriving_.run(ctx);
    return SceneStatus::Running;
}

SceneStatus BottleScanCatchScene::tickApproaching(RobotContext& ctx) {
    if (catchJudgement_.judge(ctx)) {
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[%s] ボトルキャッチ（TRAW<=%.0fmm）\n",
                label_, config_.catchDistanceMm);
        // 押し出し方向は必ず左（doc/sumo.md の絶対制約）
        setHeadingTarget(pushTurnDriving_, pushHeadingJudgement_, kPi / 2.0);
        pushTurnDriving_.inspection(ctx);
        state_ = State::TurningToPush;
        return SceneStatus::Running;
    }
    approachDriving_.run(ctx);
    return SceneStatus::Running;
}

SceneStatus BottleScanCatchScene::tickTurningToPush(RobotContext& ctx) {
    if (driveUntil(pushTurnDriving_, pushHeadingJudgement_, ctx)) {
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[%s] 押し出し方向（左）へ旋回完了\n", label_);
        state_ = State::Completed;
        return SceneStatus::Done;
    }
    return SceneStatus::Running;
}

bool BottleScanCatchScene::shouldAbortByLine(RobotContext& ctx) {
    const bool onLine = lineJudgement_.judge(ctx);
    const bool nearMaxAngle = nearMaxAngleJudgement_.judge(ctx);

    // 開始時は右ライン上にいる。最低旋回角を超え、かつラインを外してから終了条件を有効にする。
    if (!lineAbortArmed_) {
        const bool armedByAngle = lineAbortArmJudgement_.judge(ctx);
        if (armedByAngle && !onLine) {
            lineAbortArmed_ = true;
        }
        return false;
    }

    if (!onLine) {
        return false;
    }

    // 最大旋回角付近の黒線検知はチャタリング対策でスルー（最大旋回角到達を優先する）
    return !nearMaxAngle;
}

void BottleScanCatchScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", label_);
}

void BottleScanCatchScene::reset() {
    state_ = State::Scanning;
    maxAngleJudgement_.reset();
    nearMaxAngleJudgement_.reset();
    lineAbortArmJudgement_.reset();
    detectJudgement_.reset();
    catchJudgement_.reset();
    lineJudgement_.reset();
    lineAbortArmed_ = false;
}

}  // namespace kait
