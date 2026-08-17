#include "BottleSearchScene.hpp"
#include "DrivingStep.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

BottleSearchScene::BottleSearchScene(BottleDetection& detection,
                                     const BottleSearchSceneConfig& config,
                                     const char* label)
    : detection_(detection),
      label_(label),
      config_(config),
      scanDriving_(-config_.turnPower),          // 負値を渡して左旋回にする
      segmentAngleJudgement_(config_.scanStepAngleRad),
      lineAbortArmJudgement_(20.0 * kPi / 180.0),  // 開始ラインを外すまで約20度は無視する
      bottleJudgement_(config_.bottleDetectionThresholdMm),
      lineJudgement_(),
      completedScanAngleRad_(0.0),
      currentSegmentAngleRad_(0.0),
      pauseStartSec_(0.0),
      scanPhase_(ScanPhase::Turning),
      recoveryDriving_(0.0, config_.turnPower),  // 手順2の姿勢（heading=0）へ復帰する
      recoveryJudgement_(0.0, config_.headingToleranceRad),
      state_(State::Aligning),
      lineAbortArmed_(false) {}

void BottleSearchScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    detection_.found = false;
    state_ = State::Aligning;
    beginHeadingAlign(ctx, "onEnter: 手順2の姿勢へ合わせる");
}

SceneStatus BottleSearchScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::Aligning:   return tickAligning(ctx);
        case State::Scanning:   return tickScanning(ctx);
        case State::Recovering: return tickRecovering(ctx);
    }
    return SceneStatus::Failed;
}

void BottleSearchScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit: 発見=%s\n", label_, detection_.found ? "true" : "false");
}

void BottleSearchScene::reset() {
    state_ = State::Aligning;
    segmentAngleJudgement_.reset();
    lineAbortArmJudgement_.reset();
    completedScanAngleRad_ = 0.0;
    currentSegmentAngleRad_ = 0.0;
    pauseStartSec_ = 0.0;
    scanPhase_ = ScanPhase::Turning;
    lineAbortArmed_ = false;
}

void BottleSearchScene::beginScanning(RobotContext& ctx) {
    completedScanAngleRad_ = 0.0;
    pauseStartSec_ = 0.0;
    lineAbortArmJudgement_.reset();
    lineAbortArmed_ = false;
    beginNextScanSegment();
    state_ = State::Scanning;
    fprintf(ctx.device.fp, "[%s] 左旋回スキャン開始: 1区間=%.1f度, 停止=%.2f秒\n",
            label_, config_.scanStepAngleRad * 180.0 / kPi, config_.scanPauseSec);
}

void BottleSearchScene::beginNextScanSegment() {
    const double remainingAngleRad = std::max(
        0.0, config_.maxScanAngleRad - completedScanAngleRad_);
    currentSegmentAngleRad_ = std::min(config_.scanStepAngleRad, remainingAngleRad);
    segmentAngleJudgement_.setTargetAngle(currentSegmentAngleRad_);
    segmentAngleJudgement_.reset();
    scanPhase_ = ScanPhase::Turning;
}

SceneStatus BottleSearchScene::tickAligning(RobotContext& ctx) {
    if (driveUntil(recoveryDriving_, recoveryJudgement_, ctx)) {
        ctx.device.motor.setPower(0, 0);
        beginScanning(ctx);
    }
    return SceneStatus::Running;
}

void BottleSearchScene::recordDetection(RobotContext& ctx, int32_t distanceMm) {
    // 検知時の距離・角度・現在位置を記録し、極座標からボトルの絶対座標を算出する
    const auto& pos = ctx.odometry.getPosition();
    detection_.found = true;
    detection_.distanceMm = distanceMm;
    detection_.headingAtDetectionRad = pos.heading;
    detection_.robotXAtDetection = pos.x;
    detection_.robotYAtDetection = pos.y;
    detection_.bottleOdomX = pos.x + static_cast<double>(distanceMm) * std::cos(pos.heading);
    detection_.bottleOdomY = pos.y + static_cast<double>(distanceMm) * std::sin(pos.heading);
    fprintf(ctx.device.fp, "[%s] ボトル検知: 距離=%ld mm, heading=%.2f rad\n",
            label_, static_cast<long>(distanceMm), pos.heading);
}

SceneStatus BottleSearchScene::tickScanning(RobotContext& ctx) {
    const bool onLine = lineJudgement_.judge(ctx);
    const bool armedByAngle = lineAbortArmJudgement_.judge(ctx);

    // 開始時は右ライン上にいる。最低旋回角を超え、かつラインを外してから終了条件Aを有効にする。
    if (!lineAbortArmed_) {
        if (armedByAngle && !onLine) {
            lineAbortArmed_ = true;
        }
    } else if (onLine) {
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[%s] ライン検知のため探索終了（未発見）\n", label_);
        return SceneStatus::Done;
    }

    // 終了条件B（ボトル発見）: 検知情報を記録し、姿勢復帰フェーズへ遷移する。
    if (bottleJudgement_.judge(ctx)) {
        ctx.device.motor.setPower(0, 0);
        recordDetection(ctx, ctx.device.ultrasonicSensor.getDistance());
        beginHeadingAlign(ctx, "発見後に手順2の姿勢へ復帰する");
        state_ = State::Recovering;
        return SceneStatus::Running;
    }

    if (scanPhase_ == ScanPhase::Turning) {
        if (!driveUntil(scanDriving_, segmentAngleJudgement_, ctx)) {
            return SceneStatus::Running;
        }

        ctx.device.motor.setPower(0, 0);
        completedScanAngleRad_ += currentSegmentAngleRad_;
        pauseStartSec_ = ctx.elapsedSec;
        scanPhase_ = ScanPhase::Pausing;
        fprintf(ctx.device.fp, "[%s] %.1f度旋回完了、ソナー監視のため停止\n",
                label_, completedScanAngleRad_ * 180.0 / kPi);
        return SceneStatus::Running;
    }

    // 旋回指令を残さないよう、停止フェーズ中は毎tick明示的に停止する。
    ctx.device.motor.setPower(0, 0);
    if (ctx.elapsedSec - pauseStartSec_ < config_.scanPauseSec) {
        return SceneStatus::Running;
    }

    constexpr double kAngleEpsilon = 1.0e-6;
    if (completedScanAngleRad_ + kAngleEpsilon >= config_.maxScanAngleRad) {
        fprintf(ctx.device.fp, "[%s] 最大旋回角に到達（未発見）\n", label_);
        return SceneStatus::Done;
    }

    beginNextScanSegment();
    fprintf(ctx.device.fp, "[%s] 停止監視完了、次の旋回区間を開始\n", label_);
    return SceneStatus::Running;
}

SceneStatus BottleSearchScene::tickRecovering(RobotContext& ctx) {
    if (driveUntil(recoveryDriving_, recoveryJudgement_, ctx)) {
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[%s] 姿勢復帰完了\n", label_);
        return SceneStatus::Done;
    }
    return SceneStatus::Running;
}

void BottleSearchScene::beginHeadingAlign(RobotContext& ctx, const char* reason) {
    setHeadingTarget(recoveryDriving_, recoveryJudgement_, 0.0);
    recoveryDriving_.inspection(ctx);
    fprintf(ctx.device.fp, "[%s] %s heading=%.2f\n",
            label_, reason, ctx.odometry.getPosition().heading);
}

}  // namespace kait
