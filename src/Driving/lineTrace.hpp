#pragma once
#include "../Context.hpp"
#include "../Calculation/PidController.hpp"
#include "IDriving.hpp"

namespace kait {

// PID制御によるライントレース走行クラス
class LineTrace : public IDriving {
public:
    // baseSpeedとPIDゲインをコンストラクタで指定可能
    LineTrace(int baseSpeed = 40, double kp = 0.7, double ki = 0.0, double kd = 0.0);
    void inspection(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;

private:
    int baseSpeed_;
    PidController pidController_;
};

}  // namespace kait
