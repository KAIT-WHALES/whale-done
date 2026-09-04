#pragma once

namespace kait {

// 静止摩擦に負けない最低出力。
//
// 出どころは実機の測定:
//  - SpikeMCP の旋回検証: その場旋回は power=15 では無反応、power=25 で動いた
//    （左右のタイヤが逆向きに摩擦へ打ち勝つ必要があるので直進より高い）
//  - poc-forkrunning: clamp() が TURN_POWER=35 を下限として底上げしている
//
// PD制御は目標に近づくほど出力を下げるので、下限を入れないと
// 目標の手前で止まってしまい、判定が成立せず先へ進めなくなる。
constexpr int kMinStraightPower = 20;
constexpr int kMinTurnPower = 35;

// 0 は 0 のまま。0でなければ符号を保ったまま minimum まで底上げする。
inline int applyMinPower(int power, int minimum) {
    if (power == 0) {
        return 0;
    }
    if (power > 0) {
        return (power < minimum) ? minimum : power;
    }
    return (power > -minimum) ? -minimum : power;
}

}  // namespace kait
