#pragma once
#include "../Calculation/ColorClassifier.hpp"

namespace kait {

// ボトルデリバリーで「読み取ったキャリーボトルの色」を
// 色判別シーンと運搬シーンの間で共有するための状態。
// BottleDeliveryScenario が所有し、各シーンへ参照で渡す
// （ET相撲の BottleDetection と同じ役割）。
class DeliveryPlan {
public:
    // 全状態を初期化する（BottleDeliveryScenario::onEnter が呼ぶ）
    void reset();

    // 判別した色を記録する（BottlePickupScene が呼ぶ）。
    // CourseColor::Unknown を渡した場合は「判別できなかった」として扱う。
    void setColor(CourseColor color);

    // 色を判別できたか。false の場合、運搬シーンは
    // 「色一致5点」を諦めて「デリバリー1点」を狙うフォールバックへ倒す
    bool identified() const { return identified_; }

    CourseColor color() const { return color_; }

private:
    bool identified_ {false};
    CourseColor color_ {CourseColor::Unknown};
};

}  // namespace kait
