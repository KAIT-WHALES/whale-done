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
    int lineTracePower {40};

    // 走り終わりに向く向き。来た向きと逆＝ガレージ側を向いて次へ渡す
    double finishTurnDeg {180.0};
    int finishTurnPower {25};

    // アームの角度[deg]。電源投入時の下がった位置が0で、正の値で上がる。
    // 上げるとカラーセンサも前を向くのでボトルの色が読め、
    // 下げるとボトルを掴みつつセンサがコース面に戻る。
    // 60度はSpikeMCPの実機検証で使われている値。
    int32_t armRaisedDeg {60};
    int32_t armLoweredDeg {0};
    int armPower {30};

    // ボトルへ寄りながら色を読む区間
    int pickupApproachPower {30};
    double pickupMaxApproachMm {400.0};
    int pickupRequiredConsecutive {3};

    // ドロップゾーンへの運搬
    DeliveryDropSceneConfig drop {};

    // 走り終わったあとの停止時間
    double stopSec {0.5};
};

// ボトルデリバリー シナリオ（難所: 規約5.16）。
//
// 動画で説明された流れをそのままシーン列にしたもの。
// シナリオの区切りは走行距離ではなく **青マーカーの検知** で決まる。
//
//   1. 黒線を検知するまでライントレース
//        スタート位置が青線の上なので、まず青を抜けて黒線に乗り直す。
//        これで次に青を読んだときに「新しい青」だと分かる
//   2. アームを上げる（カラーセンサが前を向く）
//   3. 直進しながら前方のボトルの色を読む
//   4. アームを下げてボトルを掴む（センサがコース面に戻る）
//   5. 青線を数えながらライントレースし、色に応じた本数で曲がって置く
//        赤=2本目 / 青=3本目 / 黄=4本目
//        何本目まで行ったかは ctx.mission へ記録し、ET相撲が同じ本数だけ戻る
//   6. 来た向きと逆（ガレージ側）を向く
//   7. 停止
//
// カラーセンサはアームの基部にあり、アームを上げると前を向く
// （doc/domain-doc/detail/04_走行体Re-HackS.md）。
// アームが上がっている間はコース面が見えないので、2〜3の区間は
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
