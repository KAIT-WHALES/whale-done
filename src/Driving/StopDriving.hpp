#pragma once
#include "IDriving.hpp"

namespace kait {

// モータを停止させ続ける走行クラス。
// 「その場で止まって待つ」区間を DrivingScene + TimeJudgement で
// 表現するために使う（ガレージでの完全停止など）。
class StopDriving : public IDriving {
public:
    StopDriving() = default;
    void inspection(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;
};

}  // namespace kait
