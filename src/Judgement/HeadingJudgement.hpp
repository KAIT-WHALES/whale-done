#pragma once
#include "IJudgement.hpp"

namespace kait {

// オドメトリのheadingが目標の絶対角度に一致しているかを判定するクラス。
// AngleJudgementが「開始時からの相対回転量」を見るのに対し、
// こちらは「絶対角度への到達」を見る（姿勢補正・方向転換の完了判定用）。
class HeadingJudgement : public IJudgement {
public:
    explicit HeadingJudgement(double targetHeadingRad, double toleranceRad = 0.05);
    bool judge(RobotContext& ctx) override;

    // 目標角度を動的に変更する
    void setTargetHeading(double targetHeadingRad);

private:
    double targetHeadingRad_;
    double toleranceRad_;
};

}  // namespace kait
