#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"

namespace kait {

// ガレージ（規約5.14 フィニッシュ）シナリオの調整可能パラメータ。
// ⚠️ 距離・角度は暫定値。試走会で実測して差し替えること。
struct GarageScenarioConfig {
    // ガレージへ向かう区間の入口となる青マーカー
    bool enterFromBlueMarker {true};
    int blueConsecutiveCount {3};

    double approachDistanceMm {800.0};   // 青マーカーからガレージ手前までのライントレース距離
    int lineTracePower {40};

    double entryHeadingDeg {90.0};       // ガレージへ向く絶対角度[deg]
    double headingToleranceRad {0.15};
    int turnPower {40};

    double entryDistanceMm {200.0};      // ガレージへ進入する距離
    int entryPower {40};

    // 完全停止を継続する時間。規約の既定時間は3秒だが、
    // 判定の取りこぼしを避けるためマージンを載せている
    double holdSec {4.0};
};

// ガレージ（フィニッシュ）シナリオ。
//
// 規約5.14: 走行体の一部がガレージエリア内で3秒間 完全停止するとフィニッシュ成立。
// **成立と同時に競技終了**になるため、難所を回りきってから入ること。
// 3秒のカウント中に動くと以後そのターンでは二度と成立しない（＝3点を捨てる）。
//
// シーン構成:
//   0. 入口の青マーカー検知 : DrivingScene(LineTrace, ColorJudgement(Blue))
//   1. ガレージ手前まで走行 : DrivingScene(LineTrace, DistanceJudgement)
//   2. ガレージへ向けて旋回 : DrivingScene(TurnToHeadingDriving, HeadingJudgement)
//   3. ガレージへ進入       : DrivingScene(StraightDriving, DistanceJudgement)
//   4. 完全停止             : DrivingScene(StopDriving, TimeJudgement)
class GarageScenario : public IScenario {
public:
    explicit GarageScenario(const GarageScenarioConfig& config = GarageScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    GarageScenarioConfig config_;
    SceneRunner sceneRunner_;
};

}  // namespace kait
