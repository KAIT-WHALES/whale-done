#pragma once
#include "IDriving.hpp"

namespace kait {

// 指定パワーで直進する走行クラス。終了判定はIJudgementが行う。
class StraightDriving : public IDriving {
public:
    explicit StraightDriving(int power = 30);
    void inspection(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;

private:
    int power_;
};

}  // namespace kait
