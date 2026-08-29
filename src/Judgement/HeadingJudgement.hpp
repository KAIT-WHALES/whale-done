#pragma once
#include "IJudgement.hpp"
#include "../Calculation/Target.hpp"

namespace kait {

// オドメトリのheadingが目標の絶対角度に一致しているかを判定するクラス。
// AngleJudgementが「開始時からの相対回転量」を見るのに対し、
// こちらは「絶対角度への到達」を見る（姿勢補正・方向転換の完了判定用）。
//
// target は走行（TurnToHeadingDriving）と同じ実体を参照する。
// 目標値を2箇所に複製しないことで、走行側は0.12radで止まるのに判定側は
// 0.15radでしか成立しない、といった食い違いによる永久ループを構造的に防ぐ。
// 内部状態を持たないため reset() は不要（既定の空実装のままでよい）。
class HeadingJudgement : public IJudgement {
public:
    explicit HeadingJudgement(const HeadingTarget& target);
    bool judge(RobotContext& ctx) override;

private:
    const HeadingTarget& target_;
};

}  // namespace kait
