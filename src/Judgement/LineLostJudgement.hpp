#pragma once
#include "IJudgement.hpp"

namespace kait {

// 反射光がキャリブレーションの白輝度以上の状態が連続して続いたら、
// 「黒線を完全に見失った」（コースの終端に出た）とみなす判定。
//
// ライントレース中は反射光が目標輝度（黒白の中間）付近で細かく揺れ続けるだけなので、
// 単発で白輝度を超えただけでは終端と判定しない。白輝度に一定tick張り付いた
// ときだけ、本当に線が無くなったとみなす。
class LineLostJudgement : public IJudgement {
public:
    explicit LineLostJudgement(int requiredConsecutiveCount = 25);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    int requiredConsecutiveCount_;
    int consecutiveCount_;
};

}  // namespace kait
