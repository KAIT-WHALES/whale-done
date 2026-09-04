#include "LineTraceScenario.hpp"

#include "../Scene/DrivingScene.hpp"
#include "../Driving/lineTrace.hpp"
#include "../Driving/StopDriving.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"
#include "../Judgement/ColorJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/SequentialJudgement.hpp"

#include <cstdio>

namespace kait {

LineTraceScenario::LineTraceScenario(const LineTraceScenarioConfig& config)
    : config_(config) {}

void LineTraceScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "LineTraceScenario";

    // 指定距離、または「青を見てから黒に戻るまで」ライントレースする
    std::unique_ptr<IJudgement> endJudgement;
    if (config_.stopAtBlueMarker) {
        endJudgement = std::make_unique<SequentialJudgement>(
            std::make_unique<ColorJudgement>(
                CourseColor::Blue, config_.blueSeenConsecutiveCount, "Line1_Trace"),
            std::make_unique<LineJudgement>());
    } else {
        endJudgement = std::make_unique<DistanceJudgement>(config_.distanceMm);
    }
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.baseSpeed, config_.kp, config_.ki, config_.kd),
        std::move(endJudgement),
        "Line1_Trace"));

    // 止まって結果を確認できるようにする
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StopDriving>(),
        std::make_unique<TimeJudgement>(config_.stopSec),
        "Line2_Stop"));

    sceneRunner_.start(ctx);
    if (config_.stopAtBlueMarker) {
        fprintf(ctx.device.fp,
                "[LineTraceScenario] onEnter: speed=%d, kp=%.3f, ki=%.3f, kd=%.3f, "
                "青を見てから黒に戻るまで\n",
                config_.baseSpeed, config_.kp, config_.ki, config_.kd);
    } else {
        fprintf(ctx.device.fp,
                "[LineTraceScenario] onEnter: speed=%d, kp=%.3f, ki=%.3f, kd=%.3f, %.0f mm\n",
                config_.baseSpeed, config_.kp, config_.ki, config_.kd, config_.distanceMm);
    }
}

ScenarioStatus LineTraceScenario::tick(RobotContext& ctx) {
    sceneRunner_.tick(ctx);

    // シーンが失敗して止まったときは、シナリオも失敗として上へ伝える
    if (sceneRunner_.failed()) {
        return ScenarioStatus::Failed;
    }
    if (sceneRunner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void LineTraceScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[LineTraceScenario] onExit\n");
    sceneRunner_.reset(ctx);
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void LineTraceScenario::reset() {
    sceneRunner_.clear();
}

}  // namespace kait
