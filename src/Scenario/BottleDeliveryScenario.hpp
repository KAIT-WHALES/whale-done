#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Scene/ArmScene.hpp"
#include "../Scene/ColorReadScene.hpp"
#include "../Scene/DeliveryDropScene.hpp"
#include "../Scene/DeliveryPlan.hpp"

namespace kait {

// ボトルデリバリー（規約5.16）シナリオの調整可能パラメータ。
// ⚠️ 距離・角度は「難所組立図」が手元に無いため暫定値。試走会で実測して差し替えること。
struct BottleDeliveryScenarioConfig {
    int lineTracePower {40};

    // ピックアップ位置の青マーカーを何tick連続で見たら検知とみなすか
    int blueConsecutiveCount {3};

    // アームの角度[deg]。上げてボトルを掴み、下げて置く
    int32_t armRaisedDeg {90};
    int32_t armLoweredDeg {0};
    int armPower {40};

    // 色の読み取り
    double colorSamplingSec {1.0};
    int colorMinimumVoteCount {5};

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
//   1. 青マーカーまでライントレース      ← ここがキャリー開始の境目
//   2. アームを上げてボトルを掴む
//   3. その場でボトルの色を読み取る
//   4. 青線を数えながらライントレースし、色に応じた本数で曲がって置く
//        赤=2本目 / 青=3本目 / 黄=4本目
//   5. アームを下げてボトルを置き、離れて向きを戻す
//   6. 停止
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
