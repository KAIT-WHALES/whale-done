#pragma once
#include "IJudgement.hpp"
#include <cstdint>

namespace kait {

// 走行距離が目標距離に達したかを判定するクラス
class DistanceJudgement : public IJudgement {
public:
    explicit DistanceJudgement(double targetDistanceMm);
    bool judge(RobotContext& ctx) override;
    void reset() override;

    // 目標距離を動的に変更する（実行時に算出した距離を使う場合など）
    void setTargetDistance(double targetDistanceMm);

private:
    double targetDistanceMm_;
    int32_t startLeftEncoder_;
    int32_t startRightEncoder_;
    bool initialized_;

    // 車輪パラメータ（Odometryと同一値）
    static constexpr double kWheelDiameterMm = 56.0;
    static constexpr double kMmPerCount = (kWheelDiameterMm * 3.14159265358979) / 360.0;
};

}  // namespace kait
