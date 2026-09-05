#include "DeliveryDropScene.hpp"
#include "DrivingStep.hpp"
#include "../Judgement/SequentialJudgement.hpp"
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
      lineTrace_(config.lineTracePower, config.lineTraceKp, config.lineTraceKi, config.lineTraceKd),
      blueLineCount_(CourseColor::Blue, config.fallbackLineCount,
                     config.blueConsecutiveCount),
      turnDriving_(config.turnPower),
      turnJudgement_(config.zoneTurnDeg * kPi / 180.0),
      forwardDriving_(config.drivePower),
      backwardDriving_(-config.drivePower),
      distanceJudgement_(config.zoneEntryMm),
      lineJudgement_(),
      returnJudgement_(),
      state_(State::CountingLines),
      targetLineCount_(config.fallbackLineCount),
      returnCrossings_(0) {}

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
    returnCrossings_ = targetLineCount_ - config_.yellowLineCount;
    if (returnCrossings_ < 0) {
        returnCrossings_ = 0;
    }
    returnJudgement_.reset();

    blueLineCount_.setTargetCount(targetLineCount_);
    blueLineCount_.reset();
    lineTrace_.inspection(ctx);

    // ET相撲は実際に置いた色に関わらず、常に黄色ゾーン基準の位置から
    // お団子へ戻る。そのため引き継ぐ本数も常にyellowLineCount固定にする
    ctx.mission.deliveryBlueLineCount = config_.yellowLineCount;
    ctx.mission.bottleColor = plan_.color();

    fprintf(ctx.device.fp,
            "[%s] onEnter: 色=%s%s → %d本目の青線で曲がる（戻りは黄色ゾーン基準、追加%d本）\n",
            label_, toColorName(plan_.color()),
            plan_.identified() ? "" : "(判別失敗→デリバリー1点狙い)",
            targetLineCount_, returnCrossings_);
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
                // 侵入時と同じ向きにもう90度旋回して、来た向きと逆(ガレージ側)を
                // 直接向く（途中でライントレース向きへ戻してから改めて180度回す、
                // という二度手間をやめて1回の旋回で済ませる）
                turnDriving_ = TurnDriving(turnPowerFor(ctx));
                turnJudgement_.reset();
                fprintf(ctx.device.fp, "[%s] ボトルから離脱（%s）→ 戻る向きへ旋回\n",
                        label_, reachedLine ? "線を検知" : "上限距離");
                state_ = State::TurningToReturn;
                return SceneStatus::Running;
            }
            backwardDriving_.run(ctx);
            return SceneStatus::Running;
        }

        case State::TurningToReturn:
            if (driveUntil(turnDriving_, turnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                if (returnCrossings_ <= 0) {
                    // 黄色ゾーン（基準位置）そのものだったので、これ以上戻らなくてよい
                    fprintf(ctx.device.fp, "[%s] 復帰完了（黄色ゾーン基準の位置）\n", label_);
                    state_ = State::Completed;
                    return SceneStatus::Done;
                }
                fprintf(ctx.device.fp,
                        "[%s] 戻る向きへ旋回完了 → 黄色ゾーンの位置まで青線%d本ぶんライントレース\n",
                        label_, returnCrossings_);
                lineTrace_.inspection(ctx);
                returnJudgement_ = std::make_unique<SequentialJudgement>(
                    std::make_unique<ColorCountJudgement>(
                        CourseColor::Blue, returnCrossings_, config_.blueConsecutiveCount),
                    std::make_unique<LineJudgement>());
                state_ = State::ReturnCounting;
            }
            return SceneStatus::Running;

        case State::ReturnCounting:
            // 黄色ゾーンより奥（青・赤）に置いたときだけここを通る。
            // 青線をreturnCrossings_本数え直したあと、黒に戻ったら黄色ゾーン基準の位置とみなす
            if (driveUntil(lineTrace_, *returnJudgement_, ctx)) {
                ctx.device.motor.setPower(0, 0);
                fprintf(ctx.device.fp, "[%s] 黄色ゾーンの位置まで復帰完了\n", label_);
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
    returnCrossings_ = 0;
    returnJudgement_.reset();
    blueLineCount_.reset();
    turnJudgement_.reset();
    distanceJudgement_.reset();
    lineJudgement_.reset();
}

}  // namespace kait
