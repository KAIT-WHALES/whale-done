#pragma once

#include <vector>

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"

namespace kait {

// ゲートへ向かう1区間。「その角度を向いて、その距離だけ進む」を表す。
// heading=0 はキャリブレーション直後の車体方位（コース進行方向）を指す。
struct RallyWaypoint {
    double headingDeg;   // 向かう絶対角度[deg]
    double distanceMm;   // その向きで進む距離[mm]
    const char* label;   // ログ用の区間名
};

// ETラリー（規約5.17）シナリオの調整可能パラメータ。
struct RallyScenarioConfig {
    // 赤→青→黄の通過順（規約5.17.3）に並べたウェイポイント列。
    // ⚠️ ゲート配置は大会当日の試走前に公開される（規約6.3.1）ため、
    //    ここは試走会で実測した値に必ず差し替えること。
    std::vector<RallyWaypoint> waypoints;

    int lapCount {1};                   // 何周回ぶん繰り返すか（1周回5点/2周回10点/3周回15点）
    int turnPower {25};
    int drivePower {35};
    double headingToleranceRad {0.15};
    double gatePauseSec {0.0};          // 各区間後の停止時間（0なら停止しない）
};

// 既定のウェイポイント列（暫定値）。
// 規約の図5-26（Lコース例: 黄=G1-2〜G2-2、青=G5-3〜G5-4、赤=G2-5〜G3-5）を
// 赤→青→黄の順に並べた「形だけ」のもので、実測値ではない。
// 試走会で当日のゲート配置を測って差し替える前提。
std::vector<RallyWaypoint> defaultRallyWaypoints();

// ETラリー シナリオ（難所: 規約5.17）。
//
// 課題は「赤→青→黄の順にゲートを通過する」こと。1周回5点、3周回で15点。
// ゲートは「走行体全体」が通過して初めて成立し、通過方向と接触は不問。
// 同色の連続通過は1回と見なされるため、同じゲートを往復しても意味がない。
//
// シーン構成（waypoints × lapCount ぶん繰り返す）:
//   区間ごとに 旋回 : DrivingScene(TurnToHeadingDriving, HeadingJudgement)
//              直進 : DrivingScene(StraightDriving, DistanceJudgement)
//              停止 : DrivingScene(StopDriving, TimeJudgement)  ※gatePauseSec>0のときのみ
class RallyScenario : public IScenario {
public:
    explicit RallyScenario(const RallyScenarioConfig& config = RallyScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    // 1区間ぶんのシーン（旋回→直進→任意で停止）を登録する
    void addWaypointScenes(const RallyWaypoint& waypoint);

    RallyScenarioConfig config_;
    SceneRunner sceneRunner_;
};

}  // namespace kait
