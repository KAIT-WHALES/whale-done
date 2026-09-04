#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Scene/ArmScene.hpp"
#include "../Scene/BottlePickupScene.hpp"
#include "../Scene/DeliveryDropScene.hpp"
#include "../Scene/DeliveryPlan.hpp"

namespace kait {

// ボトルデリバリー（規約5.16）シナリオの調整可能パラメータ。
// ⚠️ 距離・角度は「難所組立図」が手元に無いため暫定値。試走会で実測して差し替えること。
struct BottleDeliveryScenarioConfig {
    // 走り終わりに向く向き。来た向きと逆＝ガレージ側を向いて次へ渡す
    double finishTurnDeg {180.0};
    int finishTurnPower {40};

    // アームの角度[deg]。電源投入時の下がった位置が0で、正の値で上がる。
    // 上げるとカラーセンサも前を向くのでボトルの色が読め、
    // 下げるとボトルを掴みつつセンサがコース面に戻る。
    // 60度はSpikeMCPの実機検証で使われている値。
    int32_t armRaisedDeg {90};
    // 下げ切りの目標。0が電源投入時の位置だが、許容誤差5度ぶん手前で
    // 止まるとカラーセンサが前を向いたままになり、ライントレースができない。
    // 少しマイナス側を狙って機械的な下限へ押し当てる。
    int32_t armLoweredDeg {-65};
    int armPower {80};

    // ボトルへ寄りながら色を読む区間
    int pickupApproachPower {40};
    double pickupMaxApproachMm {400.0};
    int pickupRequiredConsecutive {3};

    // ドロップゾーンへの運搬
    DeliveryDropSceneConfig drop {};

    // 走り終わったあとの停止時間
    double stopSec {0.5};
};

// ボトルデリバリー シナリオ（難所: 規約5.16）。
//
// **スタート時点でアームは下がっている**（カラーセンサがコース面を向いている）
// という運用を前提にする。
//
//   1. アームを上げる（カラーセンサが前を向く）
//   2. 直進しながら前方のボトルの色を読む
//   3. アームを下げてボトルを掴む（センサがコース面に戻る）
//   4. 青線を数えながらライントレースし、色に応じた本数で曲がって置く
//        黄=2本目 / 青=3本目 / 赤=4本目
//        何本目まで行ったかは ctx.mission へ記録し、ET相撲が同じ本数だけ戻る
//   5. 来た向きと逆（ガレージ側）を向く
//   6. 停止
//
// カラーセンサはアームの基部にあり、アームを上げると前を向く
// （doc/domain-doc/detail/04_走行体Re-HackS.md）。
// アームが上がっている間はコース面が見えないので、1〜2の区間は
// ライントレースではなく直進で進む。
//
// ボトルの色はスタート準備時に決まりリクエストできない（規約5.16.1）ため、
// 走行中に読む必要がある。読めなかった場合も止まらず、
// 「デリバリー1点」狙いのフォールバックへ倒す。
class BottleDeliveryScenario : public IScenario {
public:
    explicit BottleDeliveryScenario(
        const BottleDeliveryScenarioConfig& config = BottleDeliveryScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    BottleDeliveryScenarioConfig config_;
    SceneRunner sceneRunner_;
    DeliveryPlan deliveryPlan_;
};

}  // namespace kait
