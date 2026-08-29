#include "SumoScenario.hpp"

#include "../Scene/LineTraceScene.hpp"
#include "../Scene/PostureAlignScene.hpp"
#include "../Scene/BottleSearchScene.hpp"
#include "../Scene/ForkScanScene.hpp"
#include "../Scene/TurnToBottleScene.hpp"
#include "../Scene/BottleApproachScene.hpp"
#include "../Scene/PushAlignScene.hpp"
#include "../Scene/PushScene.hpp"

#include <cstdio>

namespace kait {

SumoScenario::SumoScenario(const SumoScenarioConfig& config) : config_(config) {}

void SumoScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "SumoScenario";
    // 探索セッション開始時に一度だけリセットする
    bottleSampler_.reset();

    // Lコース=+1.0, Rコース=-1.0。フィールドがLコースと線対称なため、
    // 旋回方向と目標方位はこの符号を掛けるだけで両コースに対応する。
    const double courseSign = ctx.calibration.isLeftCourse ? 1.0 : -1.0;

    const double scanMaxAngleRad = utility::degToRad(config_.scanMaxAngleDeg);
    const double scanStepAngleRad = utility::degToRad(config_.scanStepAngleDeg);

    sceneRunner_.addScene(std::make_unique<LineTraceScene>(
        LineTraceScene::Config{config_.lineTraceDistanceMm, config_.lineTracePower}));

    sceneRunner_.addScene(std::make_unique<PostureAlignScene>(
        PostureAlignScene::Config{config_.headingToleranceRad, config_.postureTurnPower}));

    // 探索の旋回方向：Lコースは左（負値）、Rコースは右（正値）
    const int searchTurnPower =
        static_cast<int>(-courseSign * static_cast<double>(config_.scanTurnPower));
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        bottleSampler_,
        BottleSearchScene::Config{
            scanMaxAngleRad,
            scanStepAngleRad,
            config_.scanPauseSec,
            searchTurnPower,
            config_.requiredHits,
            config_.bottleDetectionThresholdMm,
            config_.lineIgnoreMarginRad,
            config_.minArmRotationRad,
        }));

    // 手順3で未発見だったときだけ実行される代替フロー（スタブ）
    sceneRunner_.addScene(std::make_unique<ForkScanScene>());

    sceneRunner_.addScene(std::make_unique<TurnToBottleScene>(
        bottleSampler_,
        TurnToBottleScene::Config{config_.headingToleranceRad, config_.turnToBottlePower}));

    sceneRunner_.addScene(std::make_unique<BottleApproachScene>(
        bottleSampler_,
        BottleApproachScene::Config{
            config_.approachPower,
            config_.approachStopDistanceMm,
            config_.approachMaxDistanceMm,
        }));

    sceneRunner_.addScene(std::make_unique<PushAlignScene>(
        PushAlignScene::Config{config_.headingToleranceRad, config_.pushAlignTurnPower, courseSign}));

    sceneRunner_.addScene(std::make_unique<PushScene>(PushScene::Config{config_.pushPower}));

    sceneRunner_.start(ctx);
    fprintf(ctx.device.fp, "[SumoScenario] onEnter (course=%s)\n",
            ctx.calibration.isLeftCourse ? "L" : "R");
}

ScenarioStatus SumoScenario::tick(RobotContext& ctx) {
    const int prevIndex = sceneRunner_.currentIndex();
    sceneRunner_.tick(ctx);
    const int newIndex = sceneRunner_.currentIndex();

    // ET相撲固有の分岐：手順3(探索)で既に発見済みなら、代替フロー(ForkScan)を飛ばす。
    // (ForkScanScene自体は本実装ではスタブのため、未発見のまま通過した場合は
    //  そのままTurnToBottleScene以降へ進む。実測なしの状態で押し出しに入る
    //  フォールバック挙動は、ForkScanScene本体の実装で解消する)
    if (prevIndex == kBottleSearch && newIndex == kForkScan && bottleSampler_.found()) {
        sceneRunner_.jumpTo(kTurnToBottle);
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
