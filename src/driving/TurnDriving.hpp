#pragma once
#include "IDriving.hpp"

namespace kait {

// その場旋回する走行クラス。正の値で右旋回、負の値で左旋回。
class TurnDriving : public IDriving {
public:
    explicit TurnDriving(int turnPower = 20);
    void inspection(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;

private:
    int turnPower_;
};

}  // namespace kait
