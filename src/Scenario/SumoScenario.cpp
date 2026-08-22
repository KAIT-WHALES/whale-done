#include "SumoScenario.hpp"

#include "../Scene/DrivingScene.hpp"
#include "../Scene/BottleSearchScene.hpp"
#include "../Scene/BottleApproachScene.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"

#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"

#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

SumoScenario::SumoScenario(const SumoScenarioConfig& config) : config_(config) {}

void SumoScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "SumoScenario";
    bottleDetection_ = BottleDetection{};

    const double scanMaxAngleRad = config_.scanMaxAngleDeg * kPi / 180.0;
    const double scanStepAngleRad = config_.scanStepAngleDeg * kPi / 180.0;
    const BottleSearchSceneConfig searchConfig {
        scanMaxAngleRad,
        scanStepAngleRad,
        config_.scanPauseSec,
        config_.bottleDetectionThresholdMm,
        config_.scanTurnPower,
        config_.headingToleranceRad,
    };
    const BottleApproachSceneConfig approachConfig {
        config_.headingToleranceRad,
        config_.approachTurnPower,
        config_.approachPower,
        config_.minMoveDistanceMm,
    };

    // 手順1: 右ラインの青マーカーを起点に指定距離だけライントレースする
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<DistanceJudgement>(config_.lineTraceDistanceMm),
        "Sumo1_LineTrace"));

    // 手順2: 走行体の向きが黒ラインと平行になるように角度を調整する
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnToHeadingDriving>(0.0, config_.postureTurnPower),
        std::make_unique<HeadingJudgement>(0.0, config_.headingToleranceRad),
        "Sumo2_PostureAlign"));

    // 手順3/4: 左方向へ最大180度その場旋回しながらボトルを探索する（最大2回）
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        bottleDetection_, searchConfig, "Sumo3_BottleSearch1"));
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        bottleDetection_, searchConfig, "Sumo4_BottleSearch2"));

    // 手順5: 記録した検知情報をもとにボトルへ接近する（Y軸→X軸(左)の順で移動）
    sceneRunner_.addScene(std::make_unique<BottleApproachScene>(
        bottleDetection_, approachConfig, "Sumo5_BottleApproach"));

    // 手順6: 左側の黒ラインに到達するまでボトルを押し出す
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.pushPower),
        std::make_unique<LineJudgement>(),
        "Sumo6_Push"));

    sceneRunner_.start(ctx);
    fprintf(ctx.device.fp, "[SumoScenario] onEnter\n");
}

ScenarioStatus SumoScenario::tick(RobotContext& ctx) {
    const int idxBefore = sceneRunner_.currentIndex();
    sceneRunner_.tick(ctx);
    const int idxAfter = sceneRunner_.currentIndex();

    if (idxBefore == kSearchAttempt1 && idxAfter == kSearchAttempt2 && bottleDetection_.found) {
        // 1回目の探索でボトルを発見できたので2回目の探索をスキップする
        fprintf(ctx.device.fp, "[SumoScenario] 1回目で発見済みのため2回目の探索をスキップ\n");
        sceneRunner_.jumpTo(kBottleApproach);
    } else if (idxBefore == kSearchAttempt2 && idxAfter == kBottleApproach && !bottleDetection_.found) {
        // 現在は2回とも探索してボトルを発見できなかった場合はシナリオを打ち切るようにするが、
        // フォーク走行シーン(代替フロー)実装後、フォーク走行シーンに遷移できるようにする。
        fprintf(ctx.device.fp, "[SumoScenario] ボトル未発見のためシナリオを中断\n");
        return ScenarioStatus::Failed;
    }

    if (sceneRunner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void SumoScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[SumoScenario] onExit\n");
    sceneRunner_.reset(ctx);
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void SumoScenario::reset() {
    sceneRunner_.clear();
}

}  // namespace kait
