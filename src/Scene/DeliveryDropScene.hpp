#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "../Judgement/ColorCountJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/IJudgement.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Driving/lineTrace.hpp"
#include "DeliveryPlan.hpp"
#include <memory>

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

    int lineTracePower {35};              // 青線を数えながら走るときの速度
    double lineTraceKp {0.7};             // ライントレースのPゲイン
    double lineTraceKi {0.0};             // ライントレースのIゲイン
    double lineTraceKd {0.0};             // ライントレースのDゲイン
    int blueConsecutiveCount {3};         // 青と連続何tick見たら1本と数えるか

    double zoneTurnDeg {90.0};            // ドロップゾーンへ向くための旋回角
    int turnPower {-40};                   // 旋回速度（符号は旋回方向。Rコースでは反転する）
    double zoneEntryMm {150.0};           // 曲がってからドロップゾーンまでの距離
    int drivePower {40};

    // 置いたあとの後退。既定は「黒線を検知するまで下がる」。
    // 前進(zoneEntryMm)より後退が短いと線から外れたまま次のシナリオへ渡してしまうので、
    // 線まで戻ることを終了条件にする。
    // backUntilLine を false にすると releaseBackMm だけ下がる（線を見失うときの保険）。
    bool backUntilLine {false};
    double releaseBackMm {150.0};         // backUntilLine が false のときの後退距離
    double maxReleaseBackMm {400.0};      // 線が見つからないときに諦める上限距離
};

// キャリーボトルをドロップゾーンへ運んで置くシーン（ボトルデリバリー）。
//
// 動画の説明どおり、走行距離ではなく「青線を何本目まで数えたか」で
// ドロップゾーンを選ぶ。BottlePickupScene が DeliveryPlan に入れた色から本数を決め、
//
//   青線を数えながらライントレース → N本目で曲がる → ゾーンへ入る
//   → 後退して離れる（ボトルはこの時点で既にアームで掴んだまま）
//   → 侵入時と同じ向きにもう一度旋回して来た向きと逆（ガレージ側）を直接向く
//   → N本目が黄色ゾーン（yellowLineCount本目）より奥だった場合だけ、
//     黄色ゾーンの位置まで青線を数えながらライントレースで戻る
//
// の順に内部ステートマシンで進める。アームの上げ下げはこのシーンより前
// （BottleDeliveryScenario の ArmScene）で完結しており、ここでは動かさない。
// 「置いて離れる」までをこのシーンが持つのは、判定がリザルトポイント提示時であり
// 置いたあとに触って倒すと0点になるため。
//
// **ET相撲へ引き継ぐ位置は、実際に置いた色に関わらず常に黄色ゾーン基準にする。**
// こうしておくと ctx.mission.deliveryBlueLineCount（ET相撲がお団子へ戻るときに
// 数える本数）を常に yellowLineCount 固定にでき、シナリオをまたいだ位置合わせが
// 色によって変わらず単純になる。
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
        CountingLines,    // 青線を数えながらライントレース
        TurningToZone,    // N本目で曲がってドロップゾーンを向く
        DrivingToZone,    // ゾーンまで直進してボトルを置く位置に着ける
        Releasing,        // 後退してボトルから離れる
        TurningToReturn,  // 来た向きと逆（ガレージ側）を直接向く
        ReturnCounting,   // 黄色ゾーンより奥だった場合、その位置まで青線を数えて戻る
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
    std::unique_ptr<IJudgement> returnJudgement_;  // ReturnCountingでのみ使う

    State state_;
    int targetLineCount_;
    int returnCrossings_;  // 黄色ゾーンの位置まで戻るのに数え直す青線の本数
};

}  // namespace kait
