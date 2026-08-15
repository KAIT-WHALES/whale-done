#include "BottleSearchScene.hpp"
#include "DrivingStep.hpp"
#include <cmath>
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

BottleSearchScene::BottleSearchScene(BottleDetection& detection,
                                     double maxScanAngleRad,
                                     int32_t bottleDetectionThresholdMm,
                                     int turnPower,
                                     double headingToleranceRad,
                                     const char* label)
    : detection_(detection),
      label_(label),
      scanDriving_(-turnPower),          // 負値を渡して左旋回にする
      maxAngleJudgement_(maxScanAngleRad),
      lineAbortArmJudgement_(20.0 * kPi / 180.0),  // 開始ラインを外すまで約20度は無視する
      bottleJudgement_(bottleDetectionThresholdMm),
      lineJudgement_(),
      recoveryDriving_(0.0, turnPower),  // 手順2の姿勢（heading=0）へ復帰する
      recoveryJudgement_(0.0, headingToleranceRad),
      state_(State::Aligning),
      lineAbortArmed_(false) {}

void BottleSearchScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = label_;
    state_ = State::Aligning;
    setHeadingTarget(recoveryDriving_, recoveryJudgement_, 0.0);
    detection_.found = false;
    fprintf(ctx.device.fp, "[%s] onEnter: 手順2の姿勢へ合わせる\n", label_);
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
    maxAngleJudgement_.reset();
    lineAbortArmJudgement_.reset();
    lineAbortArmed_ = false;
}

void BottleSearchScene::beginScanning(RobotContext& ctx) {
    maxAngleJudgement_.reset();
    lineAbortArmJudgement_.reset();
    lineAbortArmed_ = false;
    state_ = State::Scanning;
    fprintf(ctx.device.fp, "[%s] 左旋回スキャン開始\n", label_);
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
    fprintf(ctx.device.fp, "[%s] ボトル検知: 距離=%d mm, heading=%.2f rad\n",
            label_, distanceMm, pos.heading);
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
        setHeadingTarget(recoveryDriving_, recoveryJudgement_, 0.0);
        state_ = State::Recovering;
        return SceneStatus::Running;
    }

    // 最大旋回角に達した場合は未発見のまま終了する
    if (driveUntil(scanDriving_, maxAngleJudgement_, ctx)) {
        ctx.device.motor.setPower(0, 0);
        fprintf(ctx.device.fp, "[%s] 最大旋回角に到達（未発見）\n", label_);
        return SceneStatus::Done;
    }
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

}  // namespace kait
