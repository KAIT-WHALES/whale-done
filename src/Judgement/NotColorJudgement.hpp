#pragma once
#include "IJudgement.hpp"
#include "../Calculation/ColorClassifier.hpp"

namespace kait {

// カラーセンサが「指定した色ではない」ことを検知したかを判定するクラス。
// ColorJudgement の逆。単発のノイズで成立しないよう、
// 連続して規定回数「その色ではない」を検知したときにtrueを返す。
//
// 「マーカーを抜けたこと」を見たいが、抜けた先の色（黒でも白でも）を
// 決め打ちしたくないときに使う。たとえばボトルデリバリーの起点は
// 青マーカーの上なので、そこを抜けたかどうかは「黒になったか」ではなく
// 「青でなくなったか」で見るほうが、黒の閾値やキャリブレーションに
// 依存せずに済む。
class NotColorJudgement : public IJudgement {
public:
    // しきい値はキャリブレーションの実測値（ctx.calibration.colorThresholds）を使う。
    // label を渡すと、実際に読んでいる色が変わるたびにBluetoothへ出す。
    // 既定のnullptrではログを出さない（ColorJudgementと同じ仕組み）。
    explicit NotColorJudgement(CourseColor excludedColor,
                               int requiredConsecutiveCount = 3,
                               const char* label = nullptr);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    CourseColor excludedColor_;
    int requiredConsecutiveCount_;
    int consecutiveCount_;
    const char* label_;
    CourseColor lastLogged_;
    bool haveLastLogged_;
};

}  // namespace kait
