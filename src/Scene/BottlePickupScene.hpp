#pragma once

#include "../Control/IScene.hpp"
#include "../Calculation/ColorClassifier.hpp"
#include "../Driving/StraightDriving.hpp"
#include "../Judgement/DistanceJudgement.hpp"
#include "DeliveryPlan.hpp"

namespace kait {

struct BottlePickupSceneConfig {
    int approachPower {40};          // 前進しながら色を見るときの速度
    double maxApproachMm {400.0};    // これだけ進んでも色が出なければ諦める
    int requiredConsecutive {3};     // 同じ色を連続何tick見たら確定とするか
};

// キャリーボトルへ寄りながら色を読むシーン（ボトルデリバリー）。
//
// **カラーセンサはアームの基部に付いていて、アームを上げるとセンサも前を向く**
// （`doc/domain-doc/detail/04_走行体Re-HackS.md`）。
// そのためアームを上げている間はコース面が見えず、ライントレースができない。
// このシーンは「アームを上げた直後・下げる直前」の区間を受け持ち、
// **直進しながら前方のボトルの色を読む**。
//
//   青マーカー検知 → アーム上げ（センサが前を向く）
//     → ★このシーン：直進しながら前方の色を読む
//     → 色が確定したらアーム下げ（ボトルを掴み、センサがコース面に戻る）
//
// 読み取った色は DeliveryPlan に入り、後続の DeliveryDropScene が
// 「何本目の青線で曲がるか」を決めるのに使う。
// maxApproachMm まで進んでも色が出なければ Unknown のまま Done を返し、
// フォールバック（デリバリー1点狙い）へ倒す。
class BottlePickupScene : public IScene {
public:
    BottlePickupScene(DeliveryPlan& plan,
                      const BottlePickupSceneConfig& config,
                      const char* label = "BottlePickupScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    DeliveryPlan& plan_;
    BottlePickupSceneConfig config_;
    const char* label_;

    StraightDriving driving_;
    DistanceJudgement distanceJudgement_;

    CourseColor lastSeen_;
    int consecutive_;
    CourseColor lastLogged_;  // 直前にログへ出した色（変化したときだけ出すため）
};

}  // namespace kait
