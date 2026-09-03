#pragma once

namespace kait {

// アーム（ポートC）を目標角度へ寄せるためのP制御。
//
// 出どころは SpikeMCP の実機検証
// (KAIT-WHALES/SpikeMCP host/src/spike_bridge/robot.py)。
// もとは whale-done の src/Moves.cpp にあった値だが、
// クラス図ベースへの作り直しのときに落ちてしまったので、ここへ戻している。
//
// 目標に近づくほど出力を弱めるが、弱すぎると静止摩擦
// （上げる向きは重力も）に負けて手前で止まってしまう。
// そのため上げ／下げそれぞれの最低出力まで底上げする。
struct ArmControlConfig {
    // これだけズレていれば power をそのまま出す（P制御の効き幅）
    double fullPowerDeg {40.0};
    // 上げる向きの最低出力（重力に逆らうぶん下げより高い）
    int minPowerUp {25};
    // 下げる向きの最低出力
    int minPowerDown {15};
};

// 目標との差[deg]と基準出力から、アームに与える出力を返す。
// diffDeg が正なら上げる向き（ポートCは正で上がる）。
int armPower(double diffDeg, int power,
             const ArmControlConfig& config = ArmControlConfig{});

}  // namespace kait
