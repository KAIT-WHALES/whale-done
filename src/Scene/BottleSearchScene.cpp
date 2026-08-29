#include "BottleSearchScene.hpp"
#include <algorithm>

namespace kait {

BottleSearchScene::BottleSearchScene(BottleSampler& sampler, const Config& config,
                                     const char* label)
    : StepScene(label),
      sampler_(sampler),
      config_(config),
      scanStartRotationRad_(0.0),
      completedScanAngleRad_(0.0),
      currentSegmentAngleRad_(0.0),
      turningDriving_(config_.turnPower),
      segmentAngleGuard_(segmentAngleTarget_),
      lineAbortGuard_(scanStartRotationRad_, config_.minArmRotationRad,
                      config_.maxScanAngleRad, config_.lineIgnoreMarginRad),
      turningStep_(turningDriving_),
      pauseEndGuard_(pauseTarget_),
      bottleFoundGuard_(sampler_, config_.requiredHits),
      pausingStep_(pausingDriving_) {
    // 優先度は追加順。「終了条件A（ライン検知）」を最優先にする。
    turningStep_.addGuard(lineAbortGuard_, kLineFound);
    turningStep_.addGuard(segmentAngleGuard_, kSegmentEnd);
    addStep(turningStep_);  // kTurningIndex

    pausingStep_.addObserver(sampler_);  // 停止中に距離センサをサンプル窓へ蓄積する
    pausingStep_.addGuard(lineAbortGuard_, kLineFound);
    pausingStep_.addGuard(bottleFoundGuard_, kBottleFound);
    pausingStep_.addGuard(pauseEndGuard_, kPauseEnd);
    addStep(pausingStep_);  // kPausingIndex
}

void BottleSearchScene::onSetup(RobotContext& ctx) {
    scanStartRotationRad_ = ctx.odometry.totalRotationRad();
    completedScanAngleRad_ = 0.0;
    pauseTarget_.set(config_.scanPauseSec);
    beginNextSegment();
}

void BottleSearchScene::beginNextSegment() {
    const double remaining = std::max(0.0, config_.maxScanAngleRad - completedScanAngleRad_);
    currentSegmentAngleRad_ = std::min(config_.scanStepAngleRad, remaining);
    segmentAngleTarget_.set(currentSegmentAngleRad_);
}

void BottleSearchScene::onOutcome(StepOutcome outcome, RobotContext& ctx) {
    switch (outcome) {
        case kLineFound:
            // 黒線検知（未発見のまま終了。sampler_.found()はfalseのまま）
            finish(SceneStatus::Done);
            return;

        case kSegmentEnd:
            completedScanAngleRad_ += currentSegmentAngleRad_;
            goTo(kPausingIndex, ctx);
            return;

        case kBottleFound:
            sampler_.commitDetection(ctx);
            finish(SceneStatus::Done);
            return;

        case kPauseEnd: {
            constexpr double kAngleEpsilon = 1.0e-6;
            if (completedScanAngleRad_ + kAngleEpsilon >= config_.maxScanAngleRad) {
                // 最大旋回角に到達（未発見のまま終了）
                finish(SceneStatus::Done);
                return;
            }
            beginNextSegment();
            goTo(kTurningIndex, ctx);
            return;
        }
    }
    finish(SceneStatus::Failed);
}

}  // namespace kait
