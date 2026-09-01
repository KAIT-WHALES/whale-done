#include "RallyScenario.hpp"

#include "../Scene/DrivingScene.hpp"

#include "../Driving/StraightDriving.hpp"
#include "../Driving/StopDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"

#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"

#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;

double toRadians(double degrees) {
    return degrees * kPi / 180.0;
}
}  // namespace

std::vector<RallyWaypoint> defaultRallyWaypoints() {
    // ⚠️ 暫定値。当日のゲート配置を実測して差し替えること。
    return {
        { 0.0,   500.0, "Rally_RedGate" },
        { 90.0,  400.0, "Rally_BlueGate" },
        { 180.0, 500.0, "Rally_YellowGate" },
    };
}

RallyScenario::RallyScenario(const RallyScenarioConfig& config)
    : config_(config) {
    if (config_.waypoints.empty()) {
        config_.waypoints = defaultRallyWaypoints();
    }
}

void RallyScenario::addWaypointScenes(const RallyWaypoint& waypoint) {
    const double headingRad = toRadians(waypoint.headingDeg);

    // ゲートの方向を向く
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnToHeadingDriving>(headingRad, config_.turnPower),
        std::make_unique<HeadingJudgement>(headingRad, config_.headingToleranceRad),
        "Rally_Turn"));

    // ゲートを通過するまで直進する。
    // 「走行体全体」が通過して初めて成立する（規約5.17.3）ので、
    // 車体の全長ぶん通り抜ける距離を設定すること。
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.drivePower),
        std::make_unique<DistanceJudgement>(waypoint.distanceMm),
        waypoint.label));

    if (config_.gatePauseSec > 0.0) {
        sceneRunner_.addScene(std::make_unique<DrivingScene>(
            std::make_unique<StopDriving>(),
            std::make_unique<TimeJudgement>(config_.gatePauseSec),
            "Rally_Pause"));
    }
}

void RallyScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "RallyScenario";

    fprintf(ctx.device.fp, "[RallyScenario] onEnter: %d周回 × %u区間\n",
            config_.lapCount, static_cast<unsigned>(config_.waypoints.size()));

    for (int lap = 0; lap < config_.lapCount; ++lap) {
        for (const auto& waypoint : config_.waypoints) {
            fprintf(ctx.device.fp, "  [%d周目] %s: %.0f度 / %.0f mm\n",
                    lap + 1, waypoint.label, waypoint.headingDeg, waypoint.distanceMm);
            addWaypointScenes(waypoint);
        }
    }

    sceneRunner_.start(ctx);
}

ScenarioStatus RallyScenario::tick(RobotContext& ctx) {
    sceneRunner_.tick(ctx);

    if (sceneRunner_.finished()) {
        return ScenarioStatus::Success;
    }
    return ScenarioStatus::Running;
}

void RallyScenario::onExit(RobotContext& ctx) {
    fprintf(ctx.device.fp, "[RallyScenario] onExit\n");
    sceneRunner_.reset(ctx);
    ctx.debug.activeScenario.clear();
    ctx.debug.activeScene.clear();
}

void RallyScenario::reset() {
    sceneRunner_.clear();
}

}  // namespace kait
