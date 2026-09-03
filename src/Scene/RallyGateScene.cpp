#include "RallyGateScene.hpp"
#include "DrivingStep.hpp"
#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

RallyGateScene::RallyGateScene(const RallyGate& gate,
                               const RallyGateSceneConfig& config)
    : gate_(gate),
      config_(config),
      lineTrace_(config.lineTracePower),
      rowJudgement_(gate.rowMarker, config.colorConsecutiveCount, config.thresholds),
      forwardDriving_(config.drivePower),
      backwardDriving_(-config.drivePower),
      distanceJudgement_(gate.passMm),
      turnDriving_(config.turnPower),
      turnJudgement_(config.turnDeg * kPi / 180.0),
      state_(State::FindRow) {}

int RallyGateScene::turnPowerFor(const RobotContext& ctx) const {
    // LコースとRコースは左右対称なので、ゲート側へ曲がる向きが逆になる
    return ctx.calibration.isLeftCourse ? config_.turnPower : -config_.turnPower;
}

void RallyGateScene::onEnter(RobotContext& ctx) {
    ctx.debug.activeScene = gate_.label;
    state_ = State::FindRow;
    rowJudgement_.reset();
    lineTrace_.inspection(ctx);
    fprintf(ctx.device.fp, "[%s] onEnter: お団子の%sマーカーまで進む（%s / %.0f mm）\n",
            gate_.label, toColorName(gate_.rowMarker),
            gate_.turnBeforePass ? "90度曲がって通る" : "そのまま直進",
            gate_.passMm);
}

SceneStatus RallyGateScene::tick(RobotContext& ctx) {
    switch (state_) {
        case State::FindRow:
            // 縦方向（Y軸）の位置決め。お団子の色マーカーで止まる
            if (driveUntil(lineTrace_, rowJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] %sマーカーを検知\n",
                        gate_.label, toColorName(gate_.rowMarker));
                distanceJudgement_.setTargetDistance(gate_.passMm);
                distanceJudgement_.reset();
                if (gate_.turnBeforePass) {
                    turnDriving_ = TurnDriving(turnPowerFor(ctx));
                    turnJudgement_.reset();
                    state_ = State::TurnToGate;
                } else {
                    state_ = State::PassGate;
                }
            }
            return SceneStatus::Running;

        case State::TurnToGate:
            if (driveUntil(turnDriving_, turnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                distanceJudgement_.setTargetDistance(gate_.passMm);
                distanceJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] 90度旋回完了 → ゲートへ\n", gate_.label);
                state_ = State::PassGate;
            }
            return SceneStatus::Running;

        case State::PassGate:
            // 横方向は自律走行。走行体全体が通り抜けるまで進む
            if (driveUntil(forwardDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] ゲート通過\n", gate_.label);
                if (!gate_.turnBeforePass) {
                    state_ = State::Completed;
                    return SceneStatus::Done;
                }
                distanceJudgement_.setTargetDistance(gate_.passMm);
                distanceJudgement_.reset();
                state_ = State::BackOut;
            }
            return SceneStatus::Running;

        case State::BackOut:
            // 通り抜けたぶんだけ下がって元の位置へ戻る
            if (driveUntil(backwardDriving_, distanceJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                turnDriving_ = TurnDriving(-turnPowerFor(ctx));
                turnJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] バック完了 → 向きを戻す\n", gate_.label);
                state_ = State::TurnBack;
            }
            return SceneStatus::Running;

        case State::TurnBack:
            if (driveUntil(turnDriving_, turnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] 向きを戻して完了\n", gate_.label);
                state_ = State::Completed;
                return SceneStatus::Done;
            }
            return SceneStatus::Running;

        case State::Completed:
            return SceneStatus::Done;
    }
    return SceneStatus::Failed;
}

void RallyGateScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    fprintf(ctx.device.fp, "[%s] onExit\n", gate_.label);
}

void RallyGateScene::reset() {
    state_ = State::FindRow;
    rowJudgement_.reset();
    distanceJudgement_.reset();
    turnJudgement_.reset();
}

}  // namespace kait
