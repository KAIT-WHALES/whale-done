#include "RallyScenario.hpp"

#include "../Scene/DrivingScene.hpp"
#include "../Driving/lineTrace.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Judgement/ColorCountJudgement.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/AnyJudgement.hpp"

#include <cstdio>

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

namespace kait {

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

std::vector<RallyGate> rallyGatesFor(RallyGatePattern pattern) {
    // 通過順は 赤→青→黄（規約5.17.3）。
    // ゲートの向きは 赤=横 / 青=縦 / 黄=横（規約5.17.2）。
    // **青（縦）だけそのまま真っすぐ通り、赤と黄（横）は90度曲がって通る。**
    //
    // ⚠️ rowMarker（お団子のどの色で縦位置を合わせるか）と passMm は暫定値。
    //    当日公開される配置を実測して差し替えること。
    switch (pattern) {
        case RallyGatePattern::B:
            return {
                { CourseColor::Red,    true,  400.0, "Rally_RedGate" },
                { CourseColor::Blue,   false, 400.0, "Rally_BlueGate" },
                { CourseColor::Yellow, true,  400.0, "Rally_YellowGate" },
            };
        case RallyGatePattern::C:
            return {
                { CourseColor::Yellow, true,  500.0, "Rally_RedGate" },
                { CourseColor::Green,  false, 400.0, "Rally_BlueGate" },
                { CourseColor::Red,    true,  500.0, "Rally_YellowGate" },
            };
        case RallyGatePattern::A:
        default:
            return {
                { CourseColor::Blue,   true,  500.0, "Rally_RedGate" },
                { CourseColor::Red,    false, 400.0, "Rally_BlueGate" },
                { CourseColor::Yellow, true,  500.0, "Rally_YellowGate" },
            };
    }
}

RallyScenario::RallyScenario(const RallyScenarioConfig& config)
    : config_(config) {
    if (config_.gates.empty()) {
        config_.gates = rallyGatesFor(config_.gatePattern);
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

    fprintf(ctx.device.fp, "[RallyScenario] onEnter: %s / %d周回 × %uゲート\n",
            rallyGatePatternName(config_.gatePattern),
            config_.lapCount, static_cast<unsigned>(config_.gates.size()));

    // お団子まで行く。ライントレースで2個目の青まで進み、
    // そこで90度旋回して直進すればお団子の線に出られる
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<ColorCountJudgement>(CourseColor::Blue, config_.approachBlueCount,
                                              config_.blueConsecutiveCount),
        "Rally0a_ToNthBlue"));

    // L/Rコースは左右対称なので向きを反転させる
    const int dangoTurnPower =
        ctx.calibration.isLeftCourse ? config_.dangoTurnPower : -config_.dangoTurnPower;
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnDriving>(dangoTurnPower),
        std::make_unique<AngleJudgement>(config_.dangoTurnDeg * kPi / 180.0),
        "Rally0b_TurnToDango"));

    // 見つからないまま走り続けるとコースから出てしまうので上限距離で打ち切る
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.findLinePower),
        std::make_unique<AnyJudgement>(
            std::make_unique<LineJudgement>(),
            std::make_unique<DistanceJudgement>(config_.findLineMaxMm)),
        "Rally0c_ToDango"));

    for (int lap = 0; lap < config_.lapCount; ++lap) {
        for (const auto& gate : config_.gates) {
            fprintf(ctx.device.fp, "  [%d周目] %s: %sマーカー / %s / %.0f mm\n",
                    lap + 1, gate.label, toColorName(gate.rowMarker),
                    gate.turnBeforePass ? "90度曲がって通る" : "そのまま直進",
                    gate.passMm);
            sceneRunner_.addScene(
                std::make_unique<RallyGateScene>(gate, config_.gateConfig));
        }
    }

    sceneRunner_.start(ctx);
}

ScenarioStatus RallyScenario::tick(RobotContext& ctx) {
    if (skipped_) {
        return ScenarioStatus::Skipped;
    }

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
