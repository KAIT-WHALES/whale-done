#pragma once

#include "../Control/IScene.hpp"
#include "../Calculation/ColorClassifier.hpp"
#include "DeliveryPlan.hpp"

namespace kait {

struct ColorReadSceneConfig {
    double samplingSec {1.0};        // 停止して色を読み続ける時間
    int minimumVoteCount {5};        // これ未満の得票しかない色は採用しない
    ColorThresholds thresholds {};   // 試走会で照明に合わせて調整する
};

// キャリーボトルの色を読み取るシーン（ボトルデリバリー）。
// その場に停止したまま規定時間カラーセンサをサンプリングし、
// 赤・青・黄の多数決で色を決めて DeliveryPlan に記録する。
//
// 判別できなかった場合も Done を返す。後続の DeliveryDropScene が
// 「色一致5点」を諦めて「デリバリー1点」狙いのフォールバックへ倒す。
class ColorReadScene : public IScene {
public:
    ColorReadScene(DeliveryPlan& plan,
                   const ColorReadSceneConfig& config,
                   const char* label = "ColorReadScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    // 得票数が最も多い色を返す。最多票が minimumVoteCount 未満なら Unknown
    CourseColor decideColor() const;

    DeliveryPlan& plan_;
    ColorReadSceneConfig config_;
    const char* label_;

    double startSec_;
    bool started_;
    int redVotes_;
    int blueVotes_;
    int yellowVotes_;
    int otherVotes_;
};

}  // namespace kait
