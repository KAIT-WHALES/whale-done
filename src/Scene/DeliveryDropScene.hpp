#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "../Driving/StraightDriving.hpp"
#include "DeliveryPlan.hpp"

namespace kait {

struct DeliveryDropSceneConfig {
    // ドロップゾーン（コース右端の赤・青・黄）へ向く絶対角度[rad]
    double zoneHeadingRad {0.0};

    // 基準点から各ドロップゾーンまでの走行距離[mm]。
    // ⚠️ 試走会で実測して差し替えること
    double redZoneDistanceMm {300.0};
    double blueZoneDistanceMm {400.0};
    double yellowZoneDistanceMm {500.0};
    // 色を判別できなかったときに向かう距離。
    // 「色一致5点」は諦め、どこかのゾーンに置いて「デリバリー1点」を取りにいく
    double fallbackZoneDistanceMm {400.0};

    double headingToleranceRad {0.15};
    int turnPower {25};
    int drivePower {35};

    // ボトルを置いたあとに離れる後退距離[mm]。
    // 判定はリザルトポイント提示時なので、置いたあと触って倒すと0点になる
    double releaseDistanceMm {80.0};
};

// キャリーボトルをドロップゾーンへ運んで置くシーン（ボトルデリバリー）。
// ColorReadScene が DeliveryPlan に記録した色から目標距離を決め、
// 「ゾーンへ旋回 → 直進で運搬 → 後退して離れる」を内部ステートマシンで進める。
class DeliveryDropScene : public IScene {
public:
    DeliveryDropScene(DeliveryPlan& plan,
                      const DeliveryDropSceneConfig& config,
                      const char* label = "DeliveryDropScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State {
        TurningToZone,   // ドロップゾーンの方向へ旋回する
        DrivingToZone,   // ゾーンまで直進してボトルを運ぶ
        Releasing,       // ボトルを置いて後退し、触れない位置まで離れる
        Completed,
    };

    // DeliveryPlan の色から運搬距離を決める
    double resolveZoneDistanceMm() const;

    DeliveryPlan& plan_;
    DeliveryDropSceneConfig config_;
    const char* label_;

    TurnToHeadingDriving turnDriving_;
    HeadingJudgement headingJudgement_;
    StraightDriving carryDriving_;
    StraightDriving releaseDriving_;
    DistanceJudgement distanceJudgement_;

    State state_;
    double zoneDistanceMm_;
};

}  // namespace kait
