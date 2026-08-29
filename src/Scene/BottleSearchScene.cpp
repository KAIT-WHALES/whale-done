#include "BottleSearchScene.hpp"
#include "DrivingStep.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

BottleSearchScene::BottleSearchScene(BottlePositionCalculator& calculator,
                                     const BottleSearchSceneConfig& config,
                                     bool isFinalAttempt,
                                     const char* label)
    : calculator_(calculator),
      label_(label),
      config_(config),
      isFinalAttempt_(isFinalAttempt),
      scanDriving_(-config_.turnPower),          // 負値を渡して左旋回にする
      recoveryDriving_(0.0, config_.turnPower),  // 手順2の姿勢（heading=0）へ合わせる
      segmentAngleJudgement_(config_.scanStepAngleRad),
      lineAbortArmJudgement_(20.0 * kPi / 180.0),  // 開始ラインを外すまで約20度は無視する
      recoveryJudgement_(0.0, config_.headingToleranceRad),
      lineJudgement_(std::make_unique<LineJudgement>()),
      bottleJudgement_(std::make_unique<BottleDetectionJudgement>(
          calculator_, config_.bottleDetectionThresholdMm)),
      completedScanAngleRad_(0.0),
      currentSegmentAngleRad_(0.0),
      pauseStartSec_(0.0),
      lineAbortArmed_(false),
      state_(State::Aligning),
      scanPhase_(ScanPhase::Turning) {}

void BottleSearchScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    // スキップ判定は行わない（2回目の探索も必ず実行する）。
    // 観測のリセットも行わない（SumoScenario::onEnter で一度だけ行う）。
    state_ = State::Aligning;
    beginHeadingAlign(ctx, "onEnter: 手順2の姿勢へ合わせる");
}

SceneStatus BottleSearchScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::Aligning: return tickAligning(ctx);
        case State::Scanning: return tickScanning(ctx);
    }
    return SceneStatus::Failed;
}

void BottleSearchScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    // 2回目の探索完了時に最終確定する（1回目では確定しない）
    if (isFinalAttempt_) {
        calculator_.finalize();
    }
    fprintf(ctx.device.fp, "[%s] onExit: 観測=%zu\n",
            label_, calculator_.observationCount());
}

void BottleSearchScene::reset() {
    state_ = State::Aligning;
    segmentAngleJudgement_.reset();
    lineAbortArmJudgement_.reset();
    bottleJudgement_->reset();
    lineJudgement_->reset();
    completedScanAngleRad_ = 0.0;
    currentSegmentAngleRad_ = 0.0;
    pauseStartSec_ = 0.0;
    lineAbortArmed_ = false;
    scanPhase_ = ScanPhase::Turning;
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

SceneStatus BottleSearchScene::tickScanning(RobotContext& ctx) {
    // 毎 tick センサー計測 → 最新値だけ更新（検知判定の前に必ず呼ぶ）
    calculator_.measure(ctx);

    // 黒線検知で探索終了（チャタリング対策: 最大旋回角付近ではスルー）
    if (shouldAbortByLine(ctx)) {
        finishSearch(ctx, "黒線検知のため探索終了（未発見）");
        return SceneStatus::Done;
    }

    // ボトル検知 → 計測結果を保存（探索は継続する。終了しない）
    if (bottleJudgement_->judge(ctx)) {
        calculator_.saveLatestMeasurement();
        fprintf(ctx.device.fp, "[%s] ボトル検知、探索を継続\n", label_);
    }

    return runScanStep(ctx);
}

SceneStatus BottleSearchScene::runScanStep(RobotContext& ctx) {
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
        finishSearch(ctx, "最大旋回角に到達（未発見）");
        return SceneStatus::Done;
    }

    beginNextScanSegment();
    fprintf(ctx.device.fp, "[%s] 停止監視完了、次の旋回区間を開始\n", label_);
    return SceneStatus::Running;
}

bool BottleSearchScene::shouldAbortByLine(RobotContext& ctx) {
    const bool onLine = lineJudgement_->judge(ctx);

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
    const bool nearMaxAngle =
        completedScanAngleRad_ >=
        config_.maxScanAngleRad - config_.lineIgnoreMarginRad;
    return !nearMaxAngle;
}

void BottleSearchScene::finishSearch(RobotContext& ctx, const char* reason) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] %s\n", label_, reason);
}

void BottleSearchScene::beginHeadingAlign(RobotContext& ctx, const char* reason) {
    setHeadingTarget(recoveryDriving_, recoveryJudgement_, 0.0);
    recoveryDriving_.inspection(ctx);
    fprintf(ctx.device.fp, "[%s] %s heading=%.2f\n",
            label_, reason, ctx.odometry.getPosition().heading);
}

}  // namespace kait
