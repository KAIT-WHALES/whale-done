#pragma once
#include "IDriving.hpp"

namespace kait {

// 片輪を止めて、もう片輪だけを回す「軸足旋回」。
//
// TurnDriving（左右逆回転の超信地旋回）と違い、止めた側の車輪を軸に弧を描く。
// ET相撲でボトルを離したあと黒線へ戻るときのように、
// その場で向きだけ変えるのではなく、少し移動しながら向きを変えたい場面で使う。
class PivotTurnDriving : public IDriving {
public:
    // turnPower が正なら右車輪を回して左車輪を軸にする（左を軸に右へ弧を描く）。
    // 負なら左車輪を回して右車輪を軸にする。
    explicit PivotTurnDriving(int turnPower = 25);
    void inspection(RobotContext& ctx) override;
    void run(RobotContext& ctx) override;

    void setTurnPower(int turnPower);

private:
    int turnPower_;
};

}  // namespace kait
