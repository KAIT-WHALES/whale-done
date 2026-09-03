#pragma once

#include "../Control/IScene.hpp"
#include "../Driving/lineTrace.hpp"

namespace kait {

struct HeadingResetSceneConfig {
    int baseSpeed {20};             // ゆっくり走る（速いと操作量が落ち着かない）
    double kp {0.7};
    double ki {0.0};
    double kd {0.0};
    double turnThreshold {3.0};     // 旋回操作量がこれ以下なら「線に沿えている」
    int requiredStableTicks {25};   // その状態が続くべきtick数（8ms×25＝0.2秒）
    double timeoutSec {5.0};        // 落ち着かないときに諦める時間
};

// 黒線を基準に車体の向きを出し直すシーン。
//
// ジャイロの heading はキャリブレーション時の向きが0のまま最後まで使われるので、
// コースを回るうちに「heading=0＝黒ラインと平行」が成り立たなくなる。
// そこで**線に沿って素直に走れている状態**を捕まえて、その向きを新しい0にする。
//
// 「素直に走れている」の判定は、ライントレースのPIDが出す旋回操作量が
// 小さいまま一定tick続いたこと。操作量が0近傍で安定しているということは、
// 線の縁に乗っていて、かつ線と平行に進んでいるということ。
// 目視で「まっすぐになったら押す」のではなく数値で決められる。
//
// 落ち着かないまま timeoutSec を過ぎたら、リセットせずに次へ進む
// （ここで止まるとシナリオ全体が進まなくなるため）。
class HeadingResetScene : public IScene {
public:
    explicit HeadingResetScene(const HeadingResetSceneConfig& config,
                               const char* label = "HeadingResetScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    HeadingResetSceneConfig config_;
    const char* label_;

    LineTrace lineTrace_;
    double startSec_;
    bool started_;
    int stableTicks_;
};

}  // namespace kait
