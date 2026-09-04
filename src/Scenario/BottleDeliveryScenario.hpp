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

    // アームの角度[deg]。**スタート時点でアームは既に上げてあるという運用前提**
    // なので、上げる動作は持たない。電源投入時のその位置が0度になる
    // （src/Device/ArmMotor.hpp）。下げ切りの目標だけを持つ。
    // 許容誤差5度ぶん手前で止まるとカラーセンサが前を向いたままになり
    // ライントレースができないので、少しマイナス側を狙って
    // 機械的な下限へ押し当てる。
    int32_t armLoweredDeg {-15};
    int armPower {40};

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
// **スタート時点でアームは既に上げてある**運用を前提にする。
// カラーセンサはアームの基部にあり、アームを上げると前を向くため
// （doc/domain-doc/detail/04_走行体Re-HackS.md）、この時点ではコース面が
// 見えず、ライントレースはできない。
//
//   1. 直進しながら前方のボトルの色を読む（アームは動かさない）
//   2. アームを下げてボトルを掴む（センサがコース面に戻り、以降ライントレース可能）
//   3. 青線を数えながらライントレースし、色に応じた本数で曲がって置く
//        赤=2本目 / 青=3本目 / 黄=4本目
//        何本目まで行ったかは ctx.mission へ記録し、ET相撲が同じ本数だけ戻る
//   4. 来た向きと逆（ガレージ側）を向く
//   5. 停止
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
