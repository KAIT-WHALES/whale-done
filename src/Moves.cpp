// 走り方（.straight / .lineTrace / .spin / .turnTo / .armTo / .stay）と、
// センサを見る終了条件（.untilBlackLine / .untilColor / .untilColorCount / .untilNear）の中身。
//
// モータへの出力はすべてこのファイルにある。動きを調整したいときはここを見る。
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "Plan.hpp"
#include "Robot.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// ライントレース（黒と白の中間の明るさをなぞる）
constexpr double kLineKp = 0.5;  // 明るさのズレに対する曲がり方の強さ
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

// 色の検知（untilColor / untilColorCount）。何周期続けて同じ色を見たら成立とするか。
// 2で16ms・走行5mm程度。1にすれば1周期で成立する。
// 色そのものの判定に使うしきい値は src/Color.hpp にある。
constexpr int kColorHits = 2;

// 距離センサの検知（untilNear）。何周期続けて近くに物が見えたら成立とするか。
// 距離は TRAW（getRawDistance）で測る。DISTL（getDistance）は黒ラベルの力士ボトルを
// 見落とすことがあり、また両者を混ぜると切り替えのたびに50ms待つため、こちらに統一する。
constexpr int kSonarHits = 2;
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

// いまカラーセンサに見えている色
Color seenColor() {
  ColorSensor::HSV hsv;
  robot().color.getHSV(hsv);  // センサ自身のLEDで照らして測る
  return classifyColor(hsv.h, hsv.s, hsv.v);
}

// untilColor の中身。1周期の読み違いで区間が終わらないよう、colors のどれかを
// 続けてkColorHits回見たら成立とする。見た色を *found に書く（nullptrなら書かない）。
Step& untilSeenColor(Step& step, std::vector<Color> colors, Color* found, const char* reason) {
  auto last = std::make_shared<Color>(Color::None);
  auto hits = std::make_shared<int>(0);
  step.onStart([last, hits, found] {
    *last = Color::None;
    *hits = 0;
    if (found != nullptr) {
      *found = Color::None;
    }
  });

  // 戻り値の型を書いておく（SPIKE-RTのヘッダでは false が int として扱われ、推論がずれるため）
  return step.until(
      [colors, last, hits, found]() -> bool {
        const Color seen = seenColor();
        const bool wanted = std::find(colors.begin(), colors.end(), seen) != colors.end();
        *hits = !wanted ? 0 : (seen == *last ? *hits + 1 : 1);
        *last = seen;
        if (*hits < kColorHits) {
          return false;
        }
        if (found != nullptr) {
          *found = seen;
          robot().print("  %s\n", colorReason(seen));
        }
        return true;
      },
      reason);
}

// untilNear の中身。mm 以内に物が見えるのを kSonarHits 回続けて見たら成立とする。
// 成立したら *found を true にする（nullptrなら書かない。区間の開始時に false へ戻す）。
Step& untilNearBy(Step& step, double mm, bool* found) {
  auto hits = std::make_shared<int>(0);
  step.onStart([hits, found] {
    *hits = 0;
    if (found != nullptr) {
      *found = false;
    }
  });

  return step.until(
      [mm, hits, found]() -> bool {
        const double distance = robot().sonar.getRawDistance();  // 取れないときは -1
        *hits = (distance > 0.0 && distance <= mm) ? *hits + 1 : 0;
        if (*hits < kSonarHits) {
          return false;
        }
        if (found != nullptr) {
          *found = true;
          robot().print("  距離センサ: %dmm に物を検知\n", static_cast<int>(distance));
        }
        return true;
      },
      "近くに物を検知");
}

}  // namespace

Step& Step::straight(int power) {
  return move([power] { robot().motor.setPower(power, power); });
}

Step& Step::stay() {
  // 走行モータだけ止める。アームは前の区間の終わりから保持されている
  // （robot().stop() を毎周期呼ぶと保持の基準角を掛け直してしまう）
  return move([] { robot().motor.setPower(0, 0); });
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

  // 区間が終わると robot().stop() がアームをその角度で保持するので、
  // 次の区間で走ってもアームは下がらない（台本側で保持の出力を書かなくてよい）。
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
  return untilSeenColor(*this, {color}, nullptr, colorReason(color));
}

Step& Step::untilColor(std::vector<Color> colors, Color& found) {
  return untilSeenColor(*this, std::move(colors), &found, "色を検知");
}

Step& Step::untilColorCount(Color color, int count) {
  return untilColorCount(color, [count] { return count; });
}

Step& Step::untilColorCount(Color color, std::function<int()> count) {
  // 本数は区間の開始時に1回だけ決める（手前の区間で読んだ色で決まる、など）
  auto target = std::make_shared<int>(0);
  auto crossed = std::make_shared<int>(0);
  auto hits = std::make_shared<int>(0);
  onStart([target, count, crossed, hits] {
    *target = count();
    *crossed = 0;
    *hits = 0;
  });

  return until(
      [color, target, crossed, hits]() -> bool {
        if (seenColor() != color) {
          *hits = 0;  // 線から外れた。次に乗ったら数え直す
          return false;
        }
        ++*hits;
        // 線の上を走り続けても1本は1本。乗ってちょうどkColorHits回目の周期でだけ数える
        if (*hits == kColorHits) {
          ++*crossed;
          robot().print("  %s（%d本目）\n", colorReason(color), *crossed);
        }
        return *crossed >= *target;
      },
      "指定の本数に到達");
}

Step& Step::untilNear(double mm) {
  return untilNearBy(*this, mm, nullptr);
}

Step& Step::untilNear(double mm, bool& found) {
  return untilNearBy(*this, mm, &found);
}

}  // namespace kait
