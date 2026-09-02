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

// ゲート配置のパターン。
// ゲートは大会当日の試走前に公開される（規約6.3.1）ため経路をハードコードできない。
// 動画の説明どおり、**スタート前のキャリブレーションで人間がハブのボタンから選ぶ**。
// 当日の配置に合わせて、ここへ実測した経路を足していく。
enum class RallyGatePattern {
    A = 0,
    B,
    C,
};

constexpr int kRallyGatePatternCount = 3;

RallyGatePattern toRallyGatePattern(int index);
int toRallyGatePatternIndex(RallyGatePattern pattern);
const char* rallyGatePatternName(RallyGatePattern pattern);

// パターンに対応するウェイポイント列を返す。
// ⚠️ いずれも暫定値。試走会・当日の試走で実測して差し替えること。
std::vector<RallyWaypoint> rallyWaypointsFor(RallyGatePattern pattern);

// ETラリー（規約5.17）シナリオの調整可能パラメータ。
struct RallyScenarioConfig {
    // 赤→青→黄の通過順（規約5.17.3）に並べたウェイポイント列。
    // 空のままなら gatePattern に対応する既定の経路を使う。
    std::vector<RallyWaypoint> waypoints;
    RallyGatePattern gatePattern {RallyGatePattern::A};

    int lapCount {1};                   // 何周回ぶん繰り返すか（1周回5点/2周回10点/3周回15点）
    int turnPower {25};
    int drivePower {35};
    double headingToleranceRad {0.15};
    double gatePauseSec {0.0};          // 各区間後の停止時間（0なら停止しない）

    int lineTracePower {40};            // 入口の青マーカーを探すときの速度
    int blueConsecutiveCount {3};
    bool enterFromBlueMarker {true};    // 先頭に「青マーカーまでライントレース」を入れるか

    // 競技開始からこの秒数を過ぎていたらラリーを丸ごと諦めてガレージへ向かう。
    // 動画の「相撲のあと時間があったらラリー、なかったらゴール」に対応する。
    // 0以下なら時間で諦めない（単体で試走するときはこちら）。
    double skipAfterSec {0.0};
};

// ETラリー シナリオ（難所: 規約5.17）。
//
// 課題は「赤→青→黄の順にゲートを通過する」こと。1周回5点、3周回で15点。
// ゲートは「走行体全体」が通過して初めて成立し、通過方向と接触は不問。
// 同色の連続通過は1回と見なされるため、同じゲートを往復しても意味がない。
//
// シーン構成:
//   入口   青マーカー検知 : DrivingScene(LineTrace, ColorJudgement(Blue))
//   以降 waypoints × lapCount ぶん繰り返す:
//          旋回 : DrivingScene(TurnToHeadingDriving, HeadingJudgement)
//          直進 : DrivingScene(StraightDriving, DistanceJudgement)
//          停止 : DrivingScene(StopDriving, TimeJudgement)  ※gatePauseSec>0のときのみ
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
    // 時間切れでラリーを諦めたか（onEnterで決まる）
    bool skipped_ {false};
};

}  // namespace kait
