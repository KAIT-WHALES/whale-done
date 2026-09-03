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

    // 直近の旋回操作量。0に近いほど「線に沿って素直に走れている」ことを表す。
    // 姿勢リセット（線と平行になった瞬間を捕まえる）の判定に使う。
    double lastTurn() const { return lastTurn_; }

private:
    int baseSpeed_;
    PidController pidController_;
    double lastTurn_ {0.0};
};

}  // namespace kait
