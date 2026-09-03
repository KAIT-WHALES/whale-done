#pragma once

#include "../Control/IScene.hpp"
#include "../Calculation/ArmControl.hpp"
#include <cstdint>

namespace kait {

struct ArmSceneConfig {
    // 目標角度[deg]。電源投入時の「下がっている位置」が0で、正の値で上がる。
    int32_t targetAngleDeg {0};
    int power {30};               // P制御の基準出力
    int32_t toleranceDeg {5};     // これ以内に入ったら到達とみなす（SpikeMCP実測）
    double timeoutSec {3.0};      // 動かしても届かないときに諦める時間
    ArmControlConfig control {};  // P制御と最低出力
};

// アームを目標角度まで動かすシーン（ボトルデリバリーの「アーム上げ／下げ」）。
//
// SPIKE API の Motor に角度指定APIが無いので、毎tick P制御で目標へ寄せる。
// 目標に近づくほど出力を落とすが、弱すぎると静止摩擦（上げる向きは重力も）に
// 負けて手前で止まるため、向きごとの最低出力まで底上げする（`ArmControl`）。
// 目標に入るか timeoutSec を過ぎたら hold() して Done を返す。
//
// ctx.device.armMotor が nullptr（アーム未搭載）の場合は
// 何もせず即 Done を返す。アーム無しの走行体でもシナリオが止まらないようにするため。
class ArmScene : public IScene {
public:
    ArmScene(const ArmSceneConfig& config, const char* label = "ArmScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    ArmSceneConfig config_;
    const char* label_;
    double startSec_;
    bool started_;
    bool skip_;
};

}  // namespace kait
