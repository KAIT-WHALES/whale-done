#pragma once

#include "../Control/IScene.hpp"
#include <cstdint>

namespace kait {

struct ArmSceneConfig {
    int32_t targetAngleDeg {0};   // 目標角度[deg]（resetAngle()位置が0）
    int power {40};               // 動かすときのパワー
    int32_t toleranceDeg {5};     // これ以内に入ったら到達とみなす
    double timeoutSec {2.0};      // 動かしても届かないときに諦める時間
};

// アームを目標角度まで動かすシーン（ボトルデリバリーの「アーム上げ／下げ」）。
//
// SPIKE API の Motor に角度指定APIが無いので、
// 毎tick 現在角度と目標角度を比べて向きを決める簡単な追従を行う。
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
