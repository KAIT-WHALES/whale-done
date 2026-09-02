#include "RallyScenario.hpp"

#include "../Scene/DrivingScene.hpp"

#include "../Driving/StraightDriving.hpp"
#include "../Driving/StopDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Driving/lineTrace.hpp"

#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/TimeJudgement.hpp"
#include "../Judgement/ColorJudgement.hpp"

#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;

double toRadians(double degrees) {
    return degrees * kPi / 180.0;
}
}  // namespace

RallyGatePattern toRallyGatePattern(int index) {
    if (index < 0 || index >= kRallyGatePatternCount) {
        return RallyGatePattern::A;
    }
    return static_cast<RallyGatePattern>(index);
}

int toRallyGatePatternIndex(RallyGatePattern pattern) {
    return static_cast<int>(pattern);
}

const char* rallyGatePatternName(RallyGatePattern pattern) {
    switch (pattern) {
        case RallyGatePattern::A: return "ゲート配置A";
        case RallyGatePattern::B: return "ゲート配置B";
        case RallyGatePattern::C: return "ゲート配置C";
        default:                  return "不明";
    }
}

std::vector<RallyWaypoint> rallyWaypointsFor(RallyGatePattern pattern) {
    // ⚠️ すべて暫定値。当日公開される配置に合わせて実測値へ差し替えること。
    // 動画の説明どおり「真ん中からスタートして回り、真ん中に戻る」形にしてある。
    switch (pattern) {
        case RallyGatePattern::B:
            return {
                {   0.0, 400.0, "Rally_RedGate" },
                { -90.0, 400.0, "Rally_BlueGate" },
                { 180.0, 400.0, "Rally_YellowGate" },
                {  90.0, 400.0, "Rally_BackToCenter" },
            };
        case RallyGatePattern::C:
            return {
                {  90.0, 500.0, "Rally_RedGate" },
                {   0.0, 400.0, "Rally_BlueGate" },
                { -90.0, 500.0, "Rally_YellowGate" },
                { 180.0, 400.0, "Rally_BackToCenter" },
            };
        case RallyGatePattern::A:
        default:
            return {
                {   0.0, 500.0, "Rally_RedGate" },
                {  90.0, 400.0, "Rally_BlueGate" },
                { 180.0, 500.0, "Rally_YellowGate" },
                { -90.0, 400.0, "Rally_BackToCenter" },
            };
    }
}

RallyScenario::RallyScenario(const RallyScenarioConfig& config)
    : config_(config) {
    if (config_.waypoints.empty()) {
        config_.waypoints = rallyWaypointsFor(config_.gatePattern);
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

    // 相撲までで時間を使い切っていたらラリーは諦め、ガレージへ向かう。
    // フィニッシュ3点とチェックポイントのほうが重いため（doc/domain-doc の戦略）
    skipped_ = (config_.skipAfterSec > 0.0 && ctx.elapsedSec >= config_.skipAfterSec);
    if (skipped_) {
        fprintf(ctx.device.fp,
                "[RallyScenario] 経過%.1f秒 >= %.1f秒 のためラリーを諦めてゴールへ\n",
                ctx.elapsedSec, config_.skipAfterSec);
        return;
    }

    fprintf(ctx.device.fp, "[RallyScenario] onEnter: %s / %d周回 × %u区間\n",
            rallyGatePatternName(config_.gatePattern),
            config_.lapCount, static_cast<unsigned>(config_.waypoints.size()));

    // 入口の青マーカーを検知するまでライントレースする（相撲からラリーへ移る境目）
    if (config_.enterFromBlueMarker) {
        sceneRunner_.addScene(std::make_unique<DrivingScene>(
            std::make_unique<LineTrace>(config_.lineTracePower),
            std::make_unique<ColorJudgement>(CourseColor::Blue, config_.blueConsecutiveCount),
            "Rally0_FindBlueMarker"));
    }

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
    if (skipped_) {
        return ScenarioStatus::Skipped;
    }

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
    skipped_ = false;
}

}  // namespace kait
