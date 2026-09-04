#include "SumoScenario.hpp"

#include "../Scene/DrivingScene.hpp"
#include "../Scene/BottleSearchScene.hpp"
#include "../Scene/ForkScanScene.hpp"
#include "../Scene/BottleApproachScene.hpp"
#include "../Scene/SumoReleaseScene.hpp"

#include "../Driving/lineTrace.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"

#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/ColorJudgement.hpp"
#include "../Judgement/ColorCountJudgement.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/AnyJudgement.hpp"
#include "../Scene/HeadingResetScene.hpp"
#include "../Driving/TurnDriving.hpp"

#include <cstdio>

namespace kait {

namespace {
constexpr double kPi = 3.14159265358979;
}  // namespace

SumoScenario::SumoScenario(const SumoScenarioConfig& config) : config_(config) {}

void SumoScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "SumoScenario";
    // 探索セッション開始時に一度だけリセットする
    // （各 BottleSearchScene::onEnter ではリセットしない）
    bottleDetection_.reset();
    bottleCalculator_.reset();

    const double scanMaxAngleRad = config_.scanMaxAngleDeg * kPi / 180.0;
    const double scanStepAngleRad = config_.scanStepAngleDeg * kPi / 180.0;
    const BottleSearchSceneConfig searchConfig {
        scanMaxAngleRad,
        scanStepAngleRad,
        config_.scanPauseSec,
        config_.bottleDetectionThresholdMm,
        config_.scanTurnPower,
        config_.headingToleranceRad,
        config_.lineIgnoreMarginRad,
    };
    const BottleApproachSceneConfig approachConfig {
        config_.headingToleranceRad,
        config_.approachTurnPower,
        config_.approachPower,
        config_.catchDistanceMm,
    };

    // デリバリーで行った本数だけ青線を戻る。
    // ctx.mission の値は onEnter 時点で確定しているので、ここで読む。
    const int returnLineCount =
        (ctx.mission.deliveryBlueLineCount > 0) ? ctx.mission.deliveryBlueLineCount : 1;
    fprintf(ctx.device.fp, "[SumoScenario] デリバリーの%d本目まで戻る\n", returnLineCount);

    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<ColorCountJudgement>(CourseColor::Blue, returnLineCount,
                                              config_.blueConsecutiveCount),
        "Sumo0a_ReturnToNthBlue"));

    // お団子側へ90度旋回する。L/Rコースは左右対称なので向きを反転させる
    const int dangoTurnPower =
        ctx.calibration.isLeftCourse ? config_.dangoTurnPower : -config_.dangoTurnPower;
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnDriving>(dangoTurnPower),
        std::make_unique<AngleJudgement>(config_.dangoTurnDeg * kPi / 180.0),
        "Sumo0b_TurnToDango"));

    // ラインが見つかるまで直進する。
    // 見つからないまま走り続けるとコースから出てしまうので上限距離で打ち切る
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.findLinePower),
        std::make_unique<AnyJudgement>(
            std::make_unique<LineJudgement>(),
            std::make_unique<DistanceJudgement>(config_.findLineMaxMm)),
        "Sumo0c_FindLine"));

    // 見つけたラインをたどってお団子の青丸まで行く
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<LineTrace>(config_.lineTracePower),
        std::make_unique<ColorJudgement>(CourseColor::Blue, config_.blueConsecutiveCount),
        "Sumo0d_ToDangoBlue"));

    // 線と平行になった向きを新しい heading=0 にする。
    // 以降の姿勢補正・探索・接近はこの向きを基準に動く
    sceneRunner_.addScene(std::make_unique<HeadingResetScene>(
        HeadingResetSceneConfig{}, "Sumo0e_HeadingReset"));

    // お団子の青丸からボトル探索位置まで前進する
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.findLinePower),
        std::make_unique<DistanceJudgement>(config_.dangoAdvanceMm),
        "Sumo1_Advance"));

    // 走行体の向きが黒ラインと平行になるように角度を調整する
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<TurnToHeadingDriving>(0.0, config_.postureTurnPower),
        std::make_unique<HeadingJudgement>(0.0, config_.headingToleranceRad),
        "Sumo2_PostureAlign"));

    // 左方向へ最大180度その場旋回しながらボトルを探索する。
    // 必ず2回実行する（検知結果はBottlePositionCalculatorに累積され、2回目完了時に確定する）。
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        bottleCalculator_, searchConfig, false, "Sumo3_BottleSearch1"));
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        bottleCalculator_, searchConfig, true, "Sumo4_BottleSearch2"));

    // 探索で未検出だった場合の代替フロー。探索済みの場合は内部でスキップされる
    sceneRunner_.addScene(std::make_unique<ForkScanScene>(
        bottleDetection_, ForkScanSceneConfig{}, "Sumo5_ForkScan"));

    // 記録した検知情報をもとにボトルの方位へ旋回し、超音波センサ実測値で直進してキャッチする
    // （キャッチ後は左（押し出し方向）へ旋回し直す）。ボトルが未検出の場合はスキップされる
    sceneRunner_.addScene(std::make_unique<BottleApproachScene>(
        bottleDetection_, approachConfig, "Sumo6_BottleApproach"));

    // 左側の黒ラインに到達するまでボトルを押し出す
    sceneRunner_.addScene(std::make_unique<DrivingScene>(
        std::make_unique<StraightDriving>(config_.pushPower),
        std::make_unique<LineJudgement>(),
        "Sumo7_Push"));

    // 少し進む → バックしてボトルを離す（アームは動かさない）→ 軸足旋回でライン復帰。
    // 相撲シナリオの終わりはこの「ライン復帰完了」であり、青マーカー検知ではない
    const SumoReleaseSceneConfig releaseConfig {
        config_.overrunMm,
        config_.overrunPower,
        config_.releaseBackMm,
        config_.releaseBackPower,
        config_.recoveryPivotPower,
        config_.recoveryMaxAngleDeg,
    };
    sceneRunner_.addScene(std::make_unique<SumoReleaseScene>(
        releaseConfig, "Sumo8_ReleaseAndRecover"));

    sceneRunner_.start(ctx);
    fprintf(ctx.device.fp, "[SumoScenario] onEnter\n");
}

ScenarioStatus SumoScenario::tick(RobotContext& ctx) {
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
