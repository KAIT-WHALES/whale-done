#include "ForkScanScene.hpp"
#include "DrivingStep.hpp"
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

ForkScanScene::ForkScanScene(BottleDetection& detection,
                             const ForkScanSceneConfig& config,
                             const char* label)
    : detection_(detection),
      config_(config),
      label_(label),
      alignDriving_(0.0, config.turnPower),
      alignJudgement_(0.0, config.headingToleranceRad),
      driving_(config.drivePower),
      turnDriving_(config.turnPower),
      distanceJudgement_(config.tineForwardMm),
      turnJudgement_(config.turnDeg * kPi / 180.0),
      state_(State::Aligning),
      tineIndex_(0),
      consecutive_(0),
      skip_(false),
      found_(false) {}

int ForkScanScene::turnPowerFor(const RobotContext& ctx) const {
    // LコースとRコースは左右対称なので、櫛をずらす向きも逆になる
    return ctx.calibration.isLeftCourse ? config_.turnPower : -config_.turnPower;
}

void ForkScanScene::beginStraight(double distanceMm, int power) {
    driving_ = StraightDriving(power);
    distanceJudgement_.setTargetDistance(distanceMm);
    distanceJudgement_.reset();
}

void ForkScanScene::beginTurn(const RobotContext& ctx, double degrees) {
    turnDriving_ = TurnDriving(turnPowerFor(ctx));
    turnJudgement_.setTargetAngle(degrees * kPi / 180.0);
    turnJudgement_.reset();
}

bool ForkScanScene::detectedBottle(RobotContext& ctx) {
    // 探索シーンと同じ DISTL で見る。TRAW と混ぜないこと
    const int32_t distance = ctx.device.ultrasonicSensor.getDistance();
    const bool near = (distance > 0) && (distance <= config_.detectionThresholdMm);

    if (near) {
        ++consecutive_;
    } else {
        consecutive_ = 0;
    }
    return consecutive_ >= config_.requiredConsecutive;
}

void ForkScanScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    reset();

    if (detection_.found()) {
        // 探索シーンで既にボトルが見つかっているため、走査は実施しない
        fprintf(ctx.device.fp, "[%s] 検出済みのためスキップ\n", label_);
        skip_ = true;
        return;
    }

    // 探索で見つからなかったので総当たりで走査する。
    // 見つけたときは正面・至近にいるので、旋回せずそのまま押し出しへ渡す。
    // 探索シーンが旋回の途中で終わっていることがあるので、
    // 走査本体を始める前にまず heading=0 へ旋回し直す
    skip_ = false;
    alignDriving_.inspection(ctx);
    fprintf(ctx.device.fp,
            "[%s] フォーク走査を開始（%d本 × 前進%.0fmm / 横%.0fmm）。まず向きを整える\n",
            label_, config_.tineCount, config_.tineForwardMm, config_.tineShiftMm);
}

SceneStatus ForkScanScene::tick(RobotContext& ctx) {
    if (skip_ || state_ == State::Completed) {
        return SceneStatus::Done;
    }

    switch (state_) {
        case State::Aligning:
            if (driveUntil(alignDriving_, alignJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] 向きを整えた → 走査開始\n", label_);
                beginStraight(config_.tineForwardMm, config_.drivePower);
                state_ = State::Forward;
            }
            return SceneStatus::Running;

        case State::Forward:
            // 前進しながらボトルを探す。見つけたらその場で走査を打ち切る
            if (detectedBottle(ctx)) {
                ctx.device.motor.setPower(0, 0);
                found_ = true;
                fprintf(ctx.device.fp, "[%s] %d本目でボトルを検知 → 走査終了\n",
                        label_, tineIndex_ + 1);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            if (driveUntil(driving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                beginStraight(config_.tineForwardMm, -config_.drivePower);
                state_ = State::Back;
            }
            return SceneStatus::Running;

        case State::Back:
            // 元の位置まで戻る（後退中は正面を見ても意味がないので探さない）
            if (driveUntil(driving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                ++tineIndex_;
                if (tineIndex_ >= config_.tineCount) {
                    fprintf(ctx.device.fp, "[%s] %d本すべて走査したが見つからなかった\n",
                            label_, config_.tineCount);
                    state_ = State::Completed;
                    return SceneStatus::Done;
                }
                beginTurn(ctx, config_.turnDeg);
                state_ = State::TurnOut;
            }
            return SceneStatus::Running;

        case State::TurnOut:
            if (driveUntil(turnDriving_, turnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                consecutive_ = 0;
                beginStraight(config_.tineShiftMm, config_.drivePower);
                state_ = State::Shift;
            }
            return SceneStatus::Running;

        case State::Shift:
            // 横へずれる間もボトルが正面に来ることがあるので探す
            if (detectedBottle(ctx)) {
                ctx.device.motor.setPower(0, 0);
                found_ = true;
                fprintf(ctx.device.fp, "[%s] 横移動中にボトルを検知 → 走査終了\n", label_);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            if (driveUntil(driving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                // 90度＋270度で1本あたり合計360度回り、向きが元へ戻る
                beginTurn(ctx, config_.turnDeg * 3.0);
                state_ = State::TurnBack;
            }
            return SceneStatus::Running;

        case State::TurnBack:
            if (driveUntil(turnDriving_, turnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                consecutive_ = 0;
                beginStraight(config_.tineForwardMm, config_.drivePower);
                state_ = State::Forward;
            }
            return SceneStatus::Running;

        case State::Completed:
            return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

void ForkScanScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit（%s）\n",
            label_, found_ ? "ボトルを検知" : "検知せず");
}

void ForkScanScene::reset() {
    state_ = State::Aligning;
    tineIndex_ = 0;
    consecutive_ = 0;
    skip_ = false;
    found_ = false;
    distanceJudgement_.reset();
    turnJudgement_.reset();
}

}  // namespace kait
