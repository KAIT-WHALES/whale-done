#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/ColorCountJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/lineTrace.hpp"
#include "DeliveryPlan.hpp"

namespace kait {

struct DeliveryDropSceneConfig {
    // ボトルの色 → 何本目の青線で曲がるか。
    // 動画の説明どおり 黄=2本目 / 青=3本目 / 赤=4本目。
    int redLineCount {4};
    int blueLineCount {3};
    int yellowLineCount {2};
    // 色が読めなかったときに向かう本数。
    // 「色一致5点」は諦めて、どこかのゾーンに置いて「デリバリー1点」を取りにいく
    int fallbackLineCount {2};

    int lineTracePower {40};              // 青線を数えながら走るときの速度
    int blueConsecutiveCount {3};         // 青と連続何tick見たら1本と数えるか

    double zoneTurnDeg {90.0};            // ドロップゾーンへ向くための旋回角
    int turnPower {-40};                   // 旋回速度（符号は旋回方向。Rコースでは反転する）
    double zoneEntryMm {150.0};           // 曲がってからドロップゾーンまでの距離
    int drivePower {40};

    // 置いたあとの後退。既定は「黒線を検知するまで下がる」。
    // 前進(zoneEntryMm)より後退が短いと線から外れたまま次のシナリオへ渡してしまうので、
    // 線まで戻ることを終了条件にする。
    // backUntilLine を false にすると releaseBackMm だけ下がる（線を見失うときの保険）。
    bool backUntilLine {true};
    double releaseBackMm {150.0};         // backUntilLine が false のときの後退距離
    double maxReleaseBackMm {400.0};      // 線が見つからないときに諦める上限距離
};

// キャリーボトルをドロップゾーンへ運んで置くシーン（ボトルデリバリー）。
//
// 動画の説明どおり、走行距離ではなく「青線を何本目まで数えたか」で
// ドロップゾーンを選ぶ。BottlePickupScene が DeliveryPlan に入れた色から本数を決め、
//
//   青線を数えながらライントレース → N本目で曲がる → ゾーンへ入る
//   → 後退して離れる（ボトルはこの時点で既にアームで掴んだまま） → 向きを戻す
//
// の順に内部ステートマシンで進める。アームの上げ下げはこのシーンより前
// （BottleDeliveryScenario の ArmScene）で完結しており、ここでは動かさない。
// 「置いて離れる」までをこのシーンが持つのは、判定がリザルトポイント提示時であり
// 置いたあとに触って倒すと0点になるため。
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
        CountingLines,   // 青線を数えながらライントレース
        TurningToZone,   // N本目で曲がってドロップゾーンを向く
        DrivingToZone,   // ゾーンまで直進してボトルを置く位置に着ける
        Releasing,       // 後退してボトルから離れる
        TurningBack,     // 向きを戻してライントレースに復帰できるようにする
        Completed,
    };

    // DeliveryPlan の色から「何本目で曲がるか」を決める
    int resolveTargetLineCount() const;
    // コースのL/Rで旋回方向を反転させた旋回パワー
    int turnPowerFor(const RobotContext& ctx) const;

    DeliveryPlan& plan_;
    DeliveryDropSceneConfig config_;
    const char* label_;

    LineTrace lineTrace_;
    ColorCountJudgement blueLineCount_;
    TurnDriving turnDriving_;
    AngleJudgement turnJudgement_;
    StraightDriving forwardDriving_;
    StraightDriving backwardDriving_;
    DistanceJudgement distanceJudgement_;
    LineJudgement lineJudgement_;

    State state_;
    int targetLineCount_;
};

}  // namespace kait
