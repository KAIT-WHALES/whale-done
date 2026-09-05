// 走り方（.straight / .lineTrace / .spin / .turnTo / .armTo）と、
// センサを見る終了条件（.untilBlackLine）の中身。
//
// モータへの出力はすべてこのファイルにある。動きを調整したいときはここを見る。
#include <cmath>
#include <memory>

#include "Plan.hpp"
#include "Robot.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// ライントレース（黒と白の中間の明るさをなぞる）
constexpr double kLineKp = 0.7;  // 明るさのズレに対する曲がり方の強さ
constexpr double kLineKi = 0.0;
constexpr double kLineKd = 0.0;

// 向き直り（turnTo）。目標との差[度]と、回っている速さ[度/秒]から出力を決める
constexpr double kTurnFullPowerDeg = 40.0;  // これだけズレていれば最大パワー
constexpr double kTurnBrake = 0.14;         // 回りすぎを抑える強さ
constexpr double kTurnFixDeg = 165.0;       // 真後ろ付近では回る向きを固定する

// アームの角度合わせ（armTo）。考え方はturnToと同じ（差と速さから出力を決める）。
// アームには「向こう側」が無いので、turnToにある±180度の正規化・向き固定は無い。
constexpr double kArmFullPowerDeg = 40.0;
constexpr double kArmBrake = 0.14;
// 目標に近づくほどP制御の出力が下がり、静止摩擦（＋上げる向きは重力）に負けて
// 目標手前で止まってしまう対策。これより小さい出力は、この値まで底上げする。
// 上げる向きは重力に逆らうぶん、下げる向きより多く要る。
constexpr int kArmMinPowerUp = 25;    // 実機で調整。それでも上がりきらないなら power 自体も上げる
constexpr int kArmMinPowerDown = 15;  // 実機で調整

// 色の検知（untilColor）。何周期続けて同じ色を見たら成立とするか。
// 2で16ms・走行5mm程度。1にすれば1周期で成立する。
// 色そのものの判定に使うしきい値は src/Color.hpp にある。
constexpr int kColorHits = 2;
// ═════════════════════════════════════════════════════════════════

// diffとrateからクランプ済みの出力を計算する（turnTo/armTo共通のP+D）。
// minPowerは静止摩擦に打ち勝つための最低出力（0なら底上げしない。turnToは今のところ0のまま）。
double pdCommand(double diff, double rate, int power, double kFullPowerDeg, double kBrake,
                  int minPower = 0) {
  double command = (power / kFullPowerDeg) * diff - kBrake * rate;
  if (command > power) {
    command = power;
  } else if (command < -power) {
    command = -power;
  }
  if (command > 0.0 && command < minPower) {
    command = minPower;
  } else if (command < 0.0 && command > -minPower) {
    command = -minPower;
  }
  return command;
}

}  // namespace

Step& Step::straight(int power) {
  return move([power] { robot().motor.setPower(power, power); });
}

Step& Step::spin(int power) {
  // 左右へ逆向きのパワーを出してその場で回る（+で右まわり）
  return move([power] { robot().motor.setPower(power, -power); });
}

Step& Step::lineTrace(int power, Edge edge) {
  // PID制御。積分値と前回のズレは、この区間のあいだ持ち越す
  double integral = 0.0;
  double previousError = 0.0;
  // 反対側のエッジをなぞるには、曲がる向きを丸ごと逆にすればよい
  const double sign = (edge == Edge::Right) ? 1.0 : -1.0;
  return move([power, integral, previousError, sign]() mutable {
    const double error = robot().color.getReflection() - robot().targetBrightness;
    integral += error * robot().deltaSec;
    const double derivative = (error - previousError) / robot().deltaSec;
    previousError = error;

    const double turn = sign * (kLineKp * error + kLineKi * integral + kLineKd * derivative);
    robot().motor.setPower(static_cast<int>(power - turn), static_cast<int>(power + turn));
  });
}

Step& Step::turnTo(double deg, int power, double toleranceDeg) {
  return turnTo([deg] { return deg; }, power, toleranceDeg);
}

Step& Step::turnTo(std::function<double()> deg, int power, double toleranceDeg) {
  // 目標の向きは区間の開始時に1回だけ決める（探索の結果など、走る直前まで決まらないことがある）。
  // 走り方と終了条件が同じ値を見るよう、1つの実体を両方から参照する。
  auto target = std::make_shared<double>(0.0);
  auto turnSign = std::make_shared<int>(0);
  auto previousDeg = std::make_shared<double>(0.0);

  onStart([target, deg, turnSign, previousDeg] {
    *target = normalizeDeg(deg());
    *turnSign = 0;
    *previousDeg = robot().headingDeg;
    robot().print("  向き直り: 目標 %d度\n", static_cast<int>(*target));
  });

  move([target, power, turnSign, previousDeg] {
    const double diff = normalizeDeg(*target - robot().headingDeg);
    const double rate = normalizeDeg(robot().headingDeg - *previousDeg) / robot().deltaSec;
    *previousDeg = robot().headingDeg;

    // 真後ろ付近は左右どちらに回っても同じ距離なので、一度決めた向きを守る
    int sign = (diff >= 0.0) ? 1 : -1;
    if (std::abs(diff) > kTurnFixDeg && *turnSign != 0) {
      sign = *turnSign;
    }
    *turnSign = sign;

    double command = pdCommand(diff, rate, power, kTurnFullPowerDeg, kTurnBrake);
    // 向きを固定しているあいだは、その向きを優先する
    if (sign * command < 0.0) {
      command = sign * std::abs(command);
    }

    int output = static_cast<int>(command);
    if (output == 0) {
      output = sign;  // 0だと動かないので、最低限の力は残す
    }
    // 正のoutputは headingDeg が増える向き（左まわり）
    robot().motor.setPower(-output, output);
  });

  return until(
      [target, toleranceDeg] {
        return std::abs(normalizeDeg(*target - robot().headingDeg)) <= toleranceDeg;
      },
      "目標の向きに到達");
}

Step& Step::armTo(double deg, int power, double toleranceDeg) {
  // turnTo() と同じ形のP制御。目標角度は区間の開始時に1回だけ決める。
  auto target = std::make_shared<double>(0.0);
  auto previousDeg = std::make_shared<double>(0.0);

  onStart([target, deg, previousDeg] {
    *target = deg;
    *previousDeg = robot().motor.getArmEncoder();
    robot().print("  アーム: 目標 %d度\n", static_cast<int>(*target));
  });

  move([target, power, previousDeg] {
    const double current = robot().motor.getArmEncoder();
    const double diff = *target - current;
    const double rate = (current - *previousDeg) / robot().deltaSec;
    *previousDeg = current;

    // 上げる（diff>0）か下げる（diff<0）かで、底上げする最低出力を変える
    const int minPower = (diff > 0.0) ? kArmMinPowerUp : kArmMinPowerDown;
    const double command = pdCommand(diff, rate, power, kArmFullPowerDeg, kArmBrake, minPower);
    robot().motor.setArmPower(static_cast<int>(command));
  });

  // ponytail: 目標に着いた周期でこの区間は終わり、以降アームへは何も出力しない
  // （turnToの駆動モータと違って、次の区間もアームの角度を維持し続けるとは限らない）。
  // 重力でアームが下がってくるようなら、hold() を呼ぶメソッドを足すか、
  // 次の区間でも armTo(同じ角度) を維持する。
  return until(
      [target, toleranceDeg] {
        return std::abs(*target - robot().motor.getArmEncoder()) <= toleranceDeg;
      },
      "アームが目標角度に到達");
}

Step& Step::untilBlackLine() {
  // 黒と白の中間より暗ければ黒線の上にいる
  return until([] { return robot().color.getReflection() <= robot().targetBrightness; },
               "黒線を検知");
}

Step& Step::untilColor(Color color) {
  // 1周期の読み違いで区間が終わらないよう、続けてkColorHits回同じ色を見たら成立とする
  auto hits = std::make_shared<int>(0);
  onStart([hits] { *hits = 0; });

  return until(
      [color, hits] {
        ColorSensor::HSV hsv;
        robot().color.getHSV(hsv);  // センサ自身のLEDで照らして測る
        const bool match = classifyColor(hsv.h, hsv.s, hsv.v) == color;
        *hits = match ? *hits + 1 : 0;
        return *hits >= kColorHits;
      },
      colorReason(color));
}

}  // namespace kait
