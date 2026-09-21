// 走り方（.straight / .straightByEncoder / .straightByGyro / .straightByBoth /
//  .lineTrace / .spin / .turnTo / .armTo / .stay）と、
// センサを見る終了条件（.untilBlackLine / .untilColor / .untilColorCount / .untilPastColor
// / .untilNear / .untilArmStall）の中身。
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
// まっすぐ走る補正（.straightByEncoder / .straightByGyro / .straightByBoth）。
// 3つとも中身は同じで、「走り出しからどれだけ曲がったか」を何で測るかだけが違う。
// 測った向きを目標に近づけるよう、左右の車輪へ出力を振り分ける。
constexpr double kStraightKp = 2.0;   // 向きのズレ1度あたり、振り分ける出力
constexpr double kStraightKd = 0.10;  // 回っている速さ[度/秒]を抑える強さ（turnToのkTurnBrakeと同じ役割）

// 左右へ振り分ける出力の上限。大きすぎると補正のたびに蛇行し、
// power より大きいと片側が逆回転する。
constexpr int kStraightFixMax = 30;

// 左右のエンコーダの差[カウント]を、曲がった角度[度]に直す値。
// 実機では、その場でちょうど1回転させて（左のカウント − 右のカウント）÷ 360 で測れる。
// ponytail: 車輪の直径56mm・左右の車輪の間隔120mmからの計算値。実機で測って差し替える。
constexpr double kStraightCountPerDeg = 4.3;

// .straightByBoth（合わせわざ）が、エンコーダで測った角度を、ジャイロの向きへ
// どれだけの速さで寄せるか（1周期＝8msあたりの割合。0〜1）。
// 毎周期はエンコーダの増分で滑らかに進めつつ、ずっとジャイロの向きへ引き戻すので、
// 車輪がすべってエンコーダが嘘をついても、少し遅れてジャイロの向きに直る。
// 0.50で、ジャイロに追いつくまでおよそ0.016秒（8ms ÷ 0.50）。
// 大きくするほどジャイロそのもの（値の暴れも拾う）に、小さくするほど
// エンコーダそのもの（すべりも信じる）に近づく。
// シミュレータで条件を振って30回比べたところ、小さくする（0.1以下）ほど車輪の
// すべりに弱くなり、.straightByGyro より横ずれが大きくなった。0.5でようやく
// 横ずれは互角、走行中のふらつきだけ .straightByGyro より小さい。
constexpr double kStraightGyroFollow = 0.50;

// ライントレース（黒と白の中間の明るさをなぞる）。.lineTrace(power, edge) の既定値。
// きついカーブなど、この値のままでは曲がりきれない区間だけ
// .lineTrace(power, edge, kp, ki, kd) でその区間だけの値を渡す。
constexpr double kLineKp = 0.5;  // 明るさのズレに対する曲がり方の強さ
constexpr double kLineKi = 0.0;
constexpr double kLineKd = 0.0;

// 向き直り（turnTo）。目標との差[度]と、回っている速さ[度/秒]から出力を決める
constexpr double kTurnFullPowerDeg = 40.0;  // これだけズレていれば最大パワー
constexpr double kTurnBrake = 0.10;         // 回りすぎを抑える強さ
constexpr double kTurnFixDeg = 165.0;       // 真後ろ付近では回る向きを固定する
// 目標に近づくほどP制御の出力が下がり、静止摩擦に負けて目標手前で止まってしまう対策。
// 実機ではその場旋回は出力25未満だと動かなかったため、35まで底上げする（実測値）。
// turnTo の既定の power（src/Plan.hpp）もこれと同じ35にしてある。power がこれ以下だと
// 比例制御の効く幅が無く、常に±35で回る（既定のままだとそうなる）。目標の手前で
// 減速させたいなら、台本で power をこれより大きく渡す。
constexpr int kMinTurnPower = 35;
// 向き直りの保険。turnTo は目標に着くまで終わらないので、車輪が引っかかると区間が終わらず、
// 以降の区間まで巻き添えになる（skipIf は区間の開始時にしか見ないので、期限でも抜けられない）。
constexpr double kTurnMaxSec = 5.0;

// その場旋回（spin / turnTo）の回転中心のズレ補正。左右へ同じ大きさの逆向きの出力を出しても、
// モータの個体差や左右の摩擦差で片輪だけよく回り、機体が前後に流れて回転中心がずれる
// （その場で回っているつもりが、少し弧を描く）。左右の車輪が進んだ量の平均
// （＝機体中心の前後の動き。robot().forwardMm）が区間の開始時のままになるよう、
// 左右の出力に同じ量を足し引きして戻す。足す量は左右で同じなので、回る速さは変わらない。
constexpr bool kSpinCenterFix = true;      // 補正する（実機で暴れるようなら false にして切る）
constexpr double kSpinCenterKp = 3.0;      // 前後のズレ[mm]に対する出力
constexpr double kSpinCenterKd = 0.10;     // 前後の速さ[mm/秒]に対する出力（戻しすぎを抑える）
constexpr int kSpinCenterMaxPower = 15;    // 補正で足し引きする出力の上限（回る動きを壊さない範囲）
constexpr double kSpinCenterDeadMm = 1.0;  // これ以下のズレは直さない（エンコーダの粗さで小刻みに揺れないように）

// アームの角度合わせ（armTo）。考え方はturnToと同じ（差と速さから出力を決める）。
// アームには「向こう側」が無いので、turnToにある±180度の正規化・向き固定は無い。
constexpr double kArmFullPowerDeg = 40.0;
constexpr double kArmBrake = 0.14;
// 目標に近づくほどP制御の出力が下がり、静止摩擦（＋上げる向きは重力）に負けて
// 目標手前で止まってしまう対策。これより小さい出力は、この値まで底上げする。
// 上げる向きは重力に逆らうぶん、下げる向きより多く要る。
constexpr int kArmMinPowerUp = 25;    // 実機で調整。それでも上がりきらないなら power 自体も上げる
constexpr int kArmMinPowerDown = 15;  // 実機で調整

// アームの押し当て検知（untilArmStall）。機械的な下限へ押し当てるときのように、
// 目標角度まで届かないまま止まる使い方で、届くのを待たずに次の区間へ進むために使う。
// 出力は出ているのにエンコーダがほとんど動かない状態が続いたら「押し当たった」とみなす。
constexpr double kArmStallDegPerSec = 20.0;  // これ以下の速さなら止まっているとみなす
constexpr int kArmStallHits = 15;            // 続けてこの周期ぶん（8ms×15＝約0.12秒）で成立
constexpr double kArmStallIgnoreSec = 0.2;   // 動き出す前に成立しないよう、開始直後は見ない

// 色の検知（untilColor / untilColorCount / untilPastColor）。何周期続けて同じ色を見たら成立とするか。
// 3で24ms・走行7.5mm程度（実機ではノイズで1〜2周期途切れることがあり、実測で3に決めた）。
// 色そのものの判定に使うしきい値は src/Color.hpp にある。
constexpr int kColorHits = 3;
// マーカーに差し掛かっている最中、ノイズで一瞬（kColorGapHits未満）途切れても
// 数え直さない猶予（実測値）。これが無いと、途切れるたびに数え直して
// kColorHits回に届かず、検知が遅れたり不安定になったりする。
constexpr int kColorGapHits = 10;
// マーカーを抜けた判定（untilPastColor）。マーカーの先で黒線に戻ったことを、
// 黒を続けてこの回数見たことで確かめる。ライントレース中の一瞬の白では抜けたとしない。
constexpr int kPastColorBlackHits = 5;
// 同じく抜けた判定の保険。ライントレースはセンサを線の縁に保つので、黒と白の中間（灰色）
// ばかりで黒がまとまって見えないことがある（シミュレータで実測）。そのときのために、
// その色を見なくなった状態がこの回数続いたら抜けたとみなす。マーカーの上での一瞬の
// 途切れより十分長く、次のマーカーまでの間隔より十分短くする（8ms×40＝約0.3秒）。
constexpr int kPastColorGapHits = 40;

// 距離センサの検知（untilNear/untilClose）。何周期続けて近くに物が見えたら
// 成立とするか（実測値）。
// untilNear は TRAW（getRawPresence）でエコーの有無だけを見る（距離のmm値は使わない。
// TRAWの往復時間から求めた距離は実測とずれが大きく、しきい値で絞ると探索中にボトルを
// 見失うため）。DISTL（getDistance）は黒ラベルの力士ボトルの弱いエコーを見落とすことが
// あり、探索中は角度も定まらないため使わない。untilClose は正面から近づく接近区間用で、
// 実測距離が欲しいのでDISTLを使う（両者を混ぜると切り替えのたびに50ms待つため、
// 区間の中では片方に統一する）。
constexpr int kSonarHits = 1;
// untilClose が見る DISTL の読みのずれ [mm]。センサの読みにこれを足した値をしきい値と
// 比べる（読みが実際より遠くて手前で止まってくれないときは負の値）。測り方は
// `make calib`（doc/calibration.md）。0.0 なら無補正。
constexpr double kSonarBiasMm = 0.0;
// ═════════════════════════════════════════════════════════════════

// diffとrateからクランプ済みの出力を計算する（turnTo/armTo共通のP+D）。
// minPowerは静止摩擦に打ち勝つための最低出力（0なら底上げしない）。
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

// その場旋回（spin / turnTo）の回転中心のズレを直すための覚え書き。
// 区間の開始で start() を呼び、毎周期 fix() が返す出力を左右の両方に足す。
// 左右に同じ量を足すので、回る速さ（左右の差）は変えずに、前後のズレだけ戻せる。
struct SpinCenter {
  double startMm {0.0};     // 区間の開始時の前後位置
  double previousMm {0.0};  // 前の周期の前後位置（前後に流れる速さを出すため）

  void start() { startMm = previousMm = robot().forwardMm; }

  int fix() {
    const double drift = robot().forwardMm - startMm;  // 前へ流れていれば+
    const double rate = (robot().forwardMm - previousMm) / robot().deltaSec;
    previousMm = robot().forwardMm;
    if (!kSpinCenterFix) {
      return 0;
    }
    // 開始位置へ戻す向き（前へ流れたなら後ろへ）の出力。P+D は turnTo と同じ考え方
    const double error = (std::abs(drift) <= kSpinCenterDeadMm) ? 0.0 : drift;
    double command = -(kSpinCenterKp * error + kSpinCenterKd * rate);
    if (command > kSpinCenterMaxPower) {
      command = kSpinCenterMaxPower;
    } else if (command < -kSpinCenterMaxPower) {
      command = -kSpinCenterMaxPower;
    }
    return static_cast<int>(command);
  }
};

// いまカラーセンサに見えている色。青は実測した判定窓（robot().blueWindow）が
// あればそちらを優先する（src/Calibration.cpp・src/Color.hpp を参照）。
Color seenColor() {
  ColorSensor::HSV hsv;
  robot().color.getHSV(hsv);  // センサ自身のLEDで照らして測る
  return classifyColor(hsv.h, hsv.s, hsv.v, robot().blueWindow);
}

// untilColor の中身。1周期の読み違いで区間が終わらないよう、colors のどれかを
// 続けてkColorHits回見たら成立とする。マーカーに差し掛かっている最中の一瞬の
// 途切れ（kColorGapHits未満）では数え直さない。見た色を *found に書く（nullptrなら書かない）。
Step& untilSeenColor(Step& step, std::vector<Color> colors, Color* found, const char* reason) {
  struct State {
    std::vector<Color> colors;
    Color seeing {Color::None};  // いま数えている候補色
    int hits {0};
    int gap {0};
  };
  auto st = std::make_shared<State>();
  st->colors = std::move(colors);

  step.onStart([st, found] {
    st->seeing = Color::None;
    st->hits = 0;
    st->gap = 0;
    if (found != nullptr) {
      *found = Color::None;
    }
  });

  return step.until(
      [st, found]() {
        const Color seen = seenColor();
        const bool wanted = std::find(st->colors.begin(), st->colors.end(), seen) != st->colors.end();
        if (wanted && seen == st->seeing) {
          st->gap = 0;
          ++st->hits;
        } else if (wanted) {
          st->seeing = seen;
          st->hits = 1;
          st->gap = 0;
        } else if (st->hits > 0) {
          // 数え始めている途中の一瞬の途切れ。すぐには数え直さない
          if (++st->gap >= kColorGapHits) {
            st->seeing = Color::None;
            st->hits = 0;
            st->gap = 0;
          }
        }
        if (st->hits < kColorHits) {
          return false;
        }
        if (found != nullptr) {
          *found = st->seeing;
          robot().print("  %s\n", colorReason(st->seeing));
        }
        return true;
      },
      reason);
}

// untilNear の中身。エコーが取れる（＝視界のどこかに物がある）のを kSonarHits 回
// 続けて見たら成立とする。距離のmm値は見ない（TRAWの距離換算はずれが大きく、
// しきい値で絞ると探索中にボトルを見失うため）。
// 成立したら *found を true にする（nullptrなら書かない。区間の開始時に false へ戻す）。
Step& untilNearBy(Step& step, bool* found) {
  auto hits = std::make_shared<int>(0);
  step.onStart([hits, found] {
    *hits = 0;
    if (found != nullptr) {
      *found = false;
    }
  });

  return step.until(
      [hits, found]() {
        const bool present = robot().sonar.getRawPresence();
        *hits = present ? *hits + 1 : 0;
        if (*hits < kSonarHits) {
          return false;
        }
        if (found != nullptr) {
          *found = true;
          robot().print("  距離センサ: 物を検知\n");
        }
        return true;
      },
      "近くに物を検知");
}

// untilClose の中身。DISTL（getDistance）で実測した距離がmm以内になるのを
// kSonarHits 回続けて見たら成立とする。正面から近づく接近区間など、角度が定まっていて
// 実測距離が欲しいときに使う（探索中の存在検知には使わない。DISTLは弱いエコーを
// 取り落とすため、黒ラベルの力士ボトルを見失うことがある）。
Step& untilCloseBy(Step& step, double mm) {
  auto hits = std::make_shared<int>(0);
  step.onStart([hits] { *hits = 0; });

  return step.until(
      [mm, hits]() {
        const int32_t raw = robot().sonar.getDistance();  // 取れないときは -1
        const double distance = raw + kSonarBiasMm;       // 読みのずれを補った距離
        *hits = (raw >= 0 && distance <= mm) ? *hits + 1 : 0;
        if (*hits < kSonarHits) {
          return false;
        }
        robot().print("  距離センサ: %dmm に物を検知（読みは%dmm）\n",
                      static_cast<int>(distance), raw);
        return true;
      },
      "近くに物を検知（実測距離）");
}

// .straightByEncoder / .straightByGyro が求めた補正を左右の車輪へ振り分ける。
// fix が正なら左へ曲げる（左の車輪を強め、右を弱める。.lineTrace の turn と同じ向き）。
// 前進でも後退でも、左右の速さの差がそのまま回る向きになるので符号は同じでよい。
void driveWithFix(int power, double fix) {
  const double limit = kStraightFixMax;
  fix = std::max(-limit, std::min(limit, fix));
  robot().motor.setPower(static_cast<int>(power - fix), static_cast<int>(power + fix));
}

// .straightByEncoder / .straightByGyro / .straightByBoth の中身。
// 向きを保ったまままっすぐ進む。deg が空なら、区間の開始時の向きをそのまま目標にする。
//
// follow は「走り出しから曲がった角度」の測り方。毎周期エンコーダの増分で進めた角度を、
// ジャイロの向きへ follow の割合だけ寄せる（1周期ごと）。
//   1.0 … 毎周期そのままジャイロの向きになる（.straightByGyro）
//   0.0 … ジャイロを見ず、エンコーダの差だけで測る（.straightByEncoder）
//   間  … エンコーダで滑らかに進め、ジャイロへじわじわ寄せる（.straightByBoth）
// エンコーダは細かく滑らかだが車輪がすべると嘘をつき、ジャイロは車輪がすべっても
// 本当の向きを見ているかわりに、値が暴れたり長く走るとドリフトしたりする。
// 合わせわざは「ふだんはエンコーダの滑らかさで走り、最後はジャイロの向きに合わせる」。
// ただしシミュレータで比べたかぎり、横ずれの小ささでは .straightByGyro を超えない
// （doc/design/plan-guide.md §3）。ふだんの直進は .straightByGyro でよい。
Step& straightHolding(Step& step, int power, std::function<double()> deg, double follow) {
  // 区間ごとの覚え書き。値ごとに std::make_shared すると、そのぶんヒープの
  // かたまりが増える（実機のヒープは32KBしかない。doc/design/memory.md）ので、
  // 1つのまとまりにして1回だけ確保する。
  struct State {
    std::function<double()> deg;  // 目標の向き（空なら区間の開始時の向き）
    double target {0.0};
    double startDeg {0.0};
    double previousDeg {0.0};
    double turned {0.0};            // 走り出しから曲がった角度（+が左まわり）
    double previousByEncoder {0.0};
    int32_t startRight {0};
    int32_t startLeft {0};
  };
  auto st = std::make_shared<State>();
  st->deg = std::move(deg);

  // 目標の向きは区間の開始時に1回だけ決める（turnTo と同じ。走る直前まで決まらないことがある）
  step.onStart([st] {
    st->startDeg = robot().headingDeg;
    st->target = st->deg ? normalizeDeg(st->deg()) : st->startDeg;
    st->startRight = robot().motor.getRightEncoder();
    st->startLeft = robot().motor.getLeftEncoder();
    st->previousDeg = st->startDeg;
    st->turned = 0.0;
    st->previousByEncoder = 0.0;
    robot().print("  直進: 向き %d度を保つ\n", static_cast<int>(st->target));
  });

  return step.move([st, power, follow] {
    // エンコーダの左右差から、この1周期で曲がったぶんを足す（細かくて滑らか）
    const double countDiff = (robot().motor.getLeftEncoder() - st->startLeft) -
                             (robot().motor.getRightEncoder() - st->startRight);
    const double byEncoder = countDiff / kStraightCountPerDeg;  // 左が進みすぎなら左へ曲がっている
    st->turned += byEncoder - st->previousByEncoder;
    st->previousByEncoder = byEncoder;

    // ジャイロの向き（車輪がすべっても本当のことを言う）へ、follow のぶんだけ寄せる
    const double byGyro = normalizeDeg(robot().headingDeg - st->startDeg);
    st->turned += follow * (byGyro - st->turned);

    const double now = normalizeDeg(st->startDeg + st->turned);
    const double diff = normalizeDeg(st->target - now);  // +なら目標は左
    const double rate = normalizeDeg(now - st->previousDeg) / robot().deltaSec;
    st->previousDeg = now;

    // 目標が左にあるぶんだけ左へ曲げ、回りすぎは回っている速さで抑える
    driveWithFix(power, kStraightKp * diff - kStraightKd * rate);
  });
}

}  // namespace

Step& Step::straight(int power) {
  // 合わせわざ（.straightByBoth）で走る。左右に同じ出力を出すだけだと、モータの個体差や
  // 床のすべりで少しずつ曲がっていくため、走り出しの向きを保ちながら進む。
  // 向きを指定したい／測り方を選びたいときだけ .straightByGyro などを名指しで使う。
  return straightByBoth(power);
}

Step& Step::straightByEncoder(int power) {
  return straightHolding(*this, power, nullptr, 0.0);
}

Step& Step::straightByGyro(int power) {
  return straightHolding(*this, power, nullptr, 1.0);
}

Step& Step::straightByGyro(int power, double deg) {
  return straightByGyro(power, [deg] { return deg; });
}

Step& Step::straightByGyro(int power, std::function<double()> deg) {
  return straightHolding(*this, power, std::move(deg), 1.0);
}

Step& Step::straightByBoth(int power) {
  return straightHolding(*this, power, nullptr, kStraightGyroFollow);
}

Step& Step::straightByBoth(int power, double deg) {
  return straightByBoth(power, [deg] { return deg; });
}

Step& Step::straightByBoth(int power, std::function<double()> deg) {
  return straightHolding(*this, power, std::move(deg), kStraightGyroFollow);
}

Step& Step::stay() {
  // 走行モータだけ止める。アームは前の区間の終わりから保持されている
  // （robot().stop() を毎周期呼ぶと保持の基準角を掛け直してしまう）
  return move([] { robot().motor.setPower(0, 0); });
}

Step& Step::spin(int power) {
  // 左右へ逆向きのパワーを出してその場で回る（+で右まわり）。
  // 左右の効きの差で機体が前後に流れる（回転中心がずれる）ぶんは、
  // 左右に同じ出力を足して開始位置へ戻す。
  auto center = std::make_shared<SpinCenter>();
  onStart([center] { center->start(); });
  return move([power, center] {
    const int fix = center->fix();
    robot().motor.setPower(power + fix, -power + fix);
  });
}

Step& Step::lineTrace(int power, Edge edge) {
  return lineTrace(power, edge, kLineKp, kLineKi, kLineKd);
}

Step& Step::lineTrace(int power, Edge edge, double kp, double ki, double kd) {
  // PID制御。積分値と前回のズレは、この区間のあいだ持ち越す
  double integral = 0.0;
  double previousError = 0.0;
  // 反対側のエッジをなぞるには、曲がる向きを丸ごと逆にすればよい
  const double sign = (edge == Edge::Right) ? 1.0 : -1.0;
  return move([power, integral, previousError, sign, kp, ki, kd]() mutable {
    const double error = robot().color.getReflection() - robot().targetBrightness;
    integral += error * robot().deltaSec;
    const double derivative = (error - previousError) / robot().deltaSec;
    previousError = error;

    const double turn = sign * (kp * error + ki * integral + kd * derivative);
    robot().motor.setPower(static_cast<int>(power - turn), static_cast<int>(power + turn));
  });
}

Step& Step::turnTo(double deg, int power, double toleranceDeg) {
  return turnTo([deg] { return deg; }, power, toleranceDeg);
}

Step& Step::turnTo(std::function<double()> deg, int power, double toleranceDeg) {
  // 区間ごとの覚え書き（まとめて1回だけ確保する。straightHolding と同じ理由）。
  struct State {
    std::function<double()> deg;
    double target {0.0};
    double previousDeg {0.0};
    int turnSign {0};
    SpinCenter center;  // 回転中心の前後のズレを戻す
  };
  auto st = std::make_shared<State>();
  st->deg = std::move(deg);

  // 目標の向きは区間の開始時に1回だけ決める（探索の結果など、走る直前まで決まらないことがある）。
  // 走り方と終了条件が同じ値を見るよう、1つの実体を両方から参照する。
  onStart([st] {
    st->target = normalizeDeg(st->deg());
    st->turnSign = 0;
    st->previousDeg = robot().headingDeg;
    st->center.start();
    robot().print("  向き直り: 目標 %d度\n", static_cast<int>(st->target));
  });

  move([st, power] {
    const double diff = normalizeDeg(st->target - robot().headingDeg);
    const double rate = normalizeDeg(robot().headingDeg - st->previousDeg) / robot().deltaSec;
    st->previousDeg = robot().headingDeg;

    // 真後ろ付近は左右どちらに回っても同じ距離なので、一度決めた向きを守る
    int sign = (diff >= 0.0) ? 1 : -1;
    if (std::abs(diff) > kTurnFixDeg && st->turnSign != 0) {
      sign = st->turnSign;
    }
    st->turnSign = sign;

    double command = pdCommand(diff, rate, power, kTurnFullPowerDeg, kTurnBrake, kMinTurnPower);
    // 向きを固定しているあいだは、その向きを優先する
    if (sign * command < 0.0) {
      command = sign * std::abs(command);
    }

    int output = static_cast<int>(command);
    if (output == 0) {
      output = sign * kMinTurnPower;  // 0だと動かないので、最低限の力は残す
    }
    // 正のoutputは headingDeg が増える向き（左まわり）。
    // 左右に同じだけ足すぶん（fix）は、回転中心が前後にずれたのを戻すためのもの
    const int fix = st->center.fix();
    robot().motor.setPower(-output + fix, output + fix);
  });

  until(
      [st, toleranceDeg] {
        return std::abs(normalizeDeg(st->target - robot().headingDeg)) <= toleranceDeg;
      },
      "目標の向きに到達");
  return until([] { return robot().stepSec >= kTurnMaxSec; }, "向き直りの時間切れ");
}

Step& Step::armTo(double deg, int power, double toleranceDeg) {
  // turnTo() と同じ形のP制御。目標角度は区間の開始時に1回だけ決める。
  struct State {
    double target {0.0};
    double previousDeg {0.0};
  };
  auto st = std::make_shared<State>();

  onStart([st, deg] {
    st->target = deg;
    st->previousDeg = robot().motor.getArmEncoder();
    robot().print("  アーム: 目標 %d度\n", static_cast<int>(st->target));
  });

  move([st, power] {
    const double current = robot().motor.getArmEncoder();
    const double diff = st->target - current;
    const double rate = (current - st->previousDeg) / robot().deltaSec;
    st->previousDeg = current;

    // 上げる（diff>0）か下げる（diff<0）かで、底上げする最低出力を変える
    const int minPower = (diff > 0.0) ? kArmMinPowerUp : kArmMinPowerDown;
    const double command = pdCommand(diff, rate, power, kArmFullPowerDeg, kArmBrake, minPower);
    robot().motor.setArmPower(static_cast<int>(command));
  });

  // 区間が終わると robot().stop() がアームをその角度で保持するので、
  // 次の区間で走ってもアームは下がらない（台本側で保持の出力を書かなくてよい）。
  return until(
      [st, toleranceDeg] {
        return std::abs(st->target - robot().motor.getArmEncoder()) <= toleranceDeg;
      },
      "アームが目標角度に到達");
}

// 押し当てで止まったことを、エンコーダの動きの小ささで見る。1周期の読み違いや
// 動き出しの前で成立しないよう、開始直後は見ず、遅い状態が続いたときだけ成立させる。
Step& Step::untilArmStall() {
  struct State {
    double previousDeg {0.0};
    int hits {0};
  };
  auto st = std::make_shared<State>();
  onStart([st] {
    st->previousDeg = robot().motor.getArmEncoder();
    st->hits = 0;
  });

  return until(
      [st]() {
        const double current = robot().motor.getArmEncoder();
        const double rate = std::abs(current - st->previousDeg) / robot().deltaSec;
        st->previousDeg = current;
        if (robot().stepSec < kArmStallIgnoreSec) {
          return false;
        }
        st->hits = (rate <= kArmStallDegPerSec) ? st->hits + 1 : 0;
        if (st->hits < kArmStallHits) {
          return false;
        }
        robot().print("  アーム: 押し当てて停止（%d度）\n", static_cast<int>(current));
        return true;
      },
      "アームが押し当てで停止");
}

Step& Step::untilBlackLine(double afterMm) {
  // 走り出しでまだ線の上（や線の外の暗い所）にいるときに即成立しないよう、
  // afterMm 進むまでは見ない。stepMm はバックしても増えるので後退にも使える。
  return until([afterMm] { return robot().stepMm >= afterMm && robot().onBlackLine(); },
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
  // 区間ごとの覚え書き（まとめて1回だけ確保する。straightHolding と同じ理由）。
  struct State {
    std::function<int()> count;
    int target {0};
    int crossed {0};
    int hits {0};
    int gap {0};
    bool onMarker {false};  // 立ち上がり検出。マーカーの上を走り続けても1本と数える
  };
  auto st = std::make_shared<State>();
  st->count = std::move(count);

  onStart([st] {
    st->target = st->count();
    st->crossed = 0;
    st->hits = 0;
    st->gap = 0;
    st->onMarker = false;
  });

  return until(
      [st, color]() {
        if (seenColor() == color) {
          st->gap = 0;
          ++st->hits;
          // マーカーに乗ってからkColorHits回目の周期で、立ち上がりとして1本数える
          if (!st->onMarker && st->hits >= kColorHits) {
            st->onMarker = true;
            ++st->crossed;
            robot().print("  %s（%d本目）\n", colorReason(color), st->crossed);
          }
        } else {
          st->hits = 0;
          if (st->onMarker) {
            // マーカーの上にいる間の一瞬の途切れで「離れた」と誤判定しないよう、
            // 一定周期連続で見えなくなってから初めて離れたとみなす
            if (++st->gap >= kColorGapHits) {
              st->onMarker = false;
              st->gap = 0;
            }
          }
        }
        return st->crossed >= st->target;
      },
      "指定の本数に到達");
}

// untilPastColor の中身。untilColorCount が「マーカーに乗った瞬間」で数えるのに対し、
// こちらは「マーカーを抜けた瞬間」で数える。マーカーの上をライントレースで走り切って
// から止まるので、線と機体が平行になった状態で次の区間へ渡せる。
//
// 「その色を続けて見た（乗った）」→「黒を続けて見た（抜けた）」で1本と数える。
// 抜けた判定に黒を使うのは、ライントレース中はセンサが線の外（白）へも出るため、
// 「その色でなくなった」だけだとマーカーの上にいるのに抜けたと判定してしまうから。
// マーカーは黒線の一部を置き換えたものなので、マーカーの上では黒は見えず、
// 抜けた先で黒線に戻る。
// ただし縁をなぞっている間は黒と白の中間（灰色）ばかりで黒がまとまって見えないことも
// あるので、その色を見なくなった状態が長く（kPastColorGapHits）続いたときも抜けたとみなす。
Step& Step::untilPastColor(Color color, std::function<int()> count) {
  // 本数は区間の開始時に1回だけ決める（手前の区間で読んだ色で決まる、など）
  // 区間ごとの覚え書き（まとめて1回だけ確保する。straightHolding と同じ理由）。
  struct State {
    std::function<int()> count;
    int target {0};
    int passed {0};
    int hits {0};       // その色を続けて見た回数
    int blackHits {0};  // 黒を続けて見た回数
    int gap {0};        // その色を見なくなってからの回数
    bool onMarker {false};
  };
  auto st = std::make_shared<State>();
  st->count = std::move(count);

  onStart([st] {
    st->target = st->count();
    st->passed = 0;
    st->hits = 0;
    st->blackHits = 0;
    st->gap = 0;
    st->onMarker = false;
  });

  return until(
      [st, color]() {
        const Color seen = seenColor();
        if (!st->onMarker) {
          // 乗るまで：その色を続けてkColorHits回見たら「乗った」。間に別の色が入ったら数え直す。
          st->hits = (seen == color) ? st->hits + 1 : 0;
          if (st->hits >= kColorHits) {
            st->onMarker = true;
            st->blackHits = 0;
            st->gap = 0;
          }
        } else {
          // 乗ってから：黒を続けてkPastColorBlackHits回見たら「抜けた」。白（線の外）が
          // 入ったら数え直すので、マーカーの上での一瞬の白では成立しない。
          // 黒がまとまって見えないときの保険として、その色を見なくなった状態が
          // kPastColorGapHits回続いたときも抜けたとみなす。
          st->blackHits = (seen == Color::Black) ? st->blackHits + 1 : 0;
          st->gap = (seen == color) ? 0 : st->gap + 1;
          if (st->blackHits >= kPastColorBlackHits || st->gap >= kPastColorGapHits) {
            st->onMarker = false;
            st->hits = 0;
            st->gap = 0;
            ++st->passed;
            robot().print("  %s（%d本目を抜けた）\n", colorReason(color), st->passed);
          }
        }
        return st->passed >= st->target;
      },
      "指定の本数を抜けた");
}

Step& Step::untilPastColor(Color color, int count) {
  return untilPastColor(color, [count] { return count; });
}

Step& Step::untilNear() {
  return untilNearBy(*this, nullptr);
}

Step& Step::untilNear(bool& found) {
  return untilNearBy(*this, &found);
}

Step& Step::untilClose(double mm) {
  return untilCloseBy(*this, mm);
}

}  // namespace kait
