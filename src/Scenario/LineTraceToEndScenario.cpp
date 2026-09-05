#include "LineTraceToEndScenario.hpp"

#include "../Scene/DrivingScene.hpp"
#include "../Driving/lineTrace.hpp"
#include "../Driving/StopDriving.hpp"
#include "../Judgement/LineLostJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"

#include <cstdio>

namespace kait {

LineTraceToEndScenario::LineTraceToEndScenario(const LineTraceToEndScenarioConfig& config)
    : config_(config) {}

void LineTraceToEndScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "LineTraceToEndScenario";

    // 黒線が完全に無くなるまでライントレースを続ける
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.baseSpeed, config_.kp, config_.ki, config_.kd),
        std::make_unique<LineLostJudgement>(config_.lineLostConsecutiveCount),
        "TempFinish1_TraceToEnd"));

    // 見失ったら停止して終わる
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StopDriving>(),
        std::make_unique<TimeJudgement>(config_.stopSec),
        "TempFinish2_Stop"));

    sceneRunner_.start(ctx);
    fprintf(ctx.device.fp,
            "[LineTraceToEndScenario] onEnter（ETラリー未実装のため暫定："
            "黒線が無くなるまでライントレースして走行プログラムを終える）\n");
}

ScenarioStatus LineTraceToEndScenario::tick(RobotContext& ctx) {
    sceneRunner_.tick(ctx);

    if (sceneRunner_.failed()) {
        return ScenarioStatus::Failed;
    }
    if (sceneRunner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void LineTraceToEndScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[LineTraceToEndScenario] onExit\n");
    sceneRunner_.reset(ctx);
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void LineTraceToEndScenario::reset() {
    sceneRunner_.clear();
}

}  // namespace kait
