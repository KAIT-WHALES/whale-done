// ET相撲の探索と同じ動きで、TRAW（超音波の往復エコー時間[µs]）の生値を測るだけの台本。
//
// 走る形は src/Plans/Sumo.cpp の 1〜3 とそっくり同じ。違うのは、向かう方位を決めて
// 進む代わりに、1度ごとの (方位, TRAW) を全部ためて、最後にCSVで吐いて止まるところ。
// 実機でしか分からないこと（どの方位にどんな値が返るか）を、走らせずに見えるようにする。
//
// ── 使い方 ─────────────────────────────────────────────────
//  1. app.cpp の makeSumoPlan / makeGoalPlan をコメントにして、代わりに
//     kait::makeSumoProbePlan(plan); を呼ぶ
//  2. 相撲と同じ置き方（団子の青の上）でスタートする
//  3. Bluetoothのシリアルに出るCSVを受けて保存する。形は
//
//       #probe sweeps=2 power=30 maxdeg=180 every=2
//       deg,us,mm,pass
//       0,1015,174,1
//       1,-1,-1,1
//       ...
//       #done samples=706 echo=280
//
//     deg  … 探索を始めてから振った角度[度]（0＝基準の向き。相撲の scanBearing と同じ目盛り）
//     us   … TRAWの生値[µs]。**エコーなしの 32767 もそのまま出す**。pbioエラーは -1
//     mm   … us から距離に直したもの（UltrasonicSensor::kSoundMmPerUs 換算）。取れないときは -1
//     pass … 何回目の片道か（1,2,3… 奇数が往路・偶数が復路）
//
// 値をいじって測り直すときは、下の「実機で合わせる値」を触る（make params の画面にも出る）。
#include <cmath>
#include <cstdio>

#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 1. 移動（ライントレース）。**src/Plans/Sumo.cpp と同じ値にしておくこと。**
// ここがずれると、相撲とは違う場所で測ることになる。
constexpr int kMovePower = 30;
constexpr double kMoveMm = 190.0;

// 3. スイープ。ここも相撲と同じ値から始める。
// ただし測り直しでは変えてよい（旋回を遅くするとソナーが1つの向きに留まる時間が延びる）。
constexpr int kScanPower = 30;
constexpr double kMaxScanDeg = 180.0;
constexpr double kLineValidFromDeg = 120.0;

// 何往復ぶん測るか。1往復＝片道2回。多いほど同じ方位のばらつきが見えるが、そのぶん
// ためられるサンプル数（kMaxSamples）を食う。
constexpr int kSweepCount = 2;

// 何周期に1回ためるか。1なら毎周期（8ms）。旋回は30パワーで約32度/秒なので、
// 2なら1度あたり片道2サンプル、往復4回で1度あたり8サンプルになる。
// 小さくするほど細かく見えるが、kMaxSamples を早く使い切る。
constexpr int kSampleEveryTicks = 2;

// CSVを吐く速さ[行/周期]。8msごとにこの行数だけ出す。
// 増やすとBluetoothが詰まって周期タスクが遅れるので、迷ったら増やさない。
constexpr int kPrintLinesPerTick = 2;
// ═════════════════════════════════════════════════════════════════

// ためられるサンプル数。既定（2往復・2周期に1回）で ≒ 1400。
// 1つ5バイト使うので、増やすときはRAMに注意する。
constexpr int kMaxSamples = 1600;

int16_t sampleDeg[kMaxSamples];
int16_t sampleUs[kMaxSamples];
int8_t samplePass[kMaxSamples];
int sampleCount = 0;
int tickCount = 0;

double probeZeroDeg = 0.0;  // 測り始めの向き（相撲の sumoZeroDeg にあたる）
double scanOriginDeg = 0.0;
double scanDirSign = 1.0;
int currentPass = 0;

// 探索を始めてから振った角度[度]。相撲の scanBearing() と同じ目盛り。
double scanBearing() {
  return scanDirSign * (robot().rotatedDeg - scanOriginDeg);
}

// 毎周期の記録。生の値をそのままためる（ここでは何も捨てない）。
void recordSample() {
  if (++tickCount < kSampleEveryTicks) {
    return;
  }
  tickCount = 0;
  if (sampleCount >= kMaxSamples) {
    return;
  }
  const int32_t us = robot().sonar.getRawMicroseconds();
  const long deg = std::lround(scanBearing());
  sampleDeg[sampleCount] = static_cast<int16_t>(deg);
  sampleUs[sampleCount] = static_cast<int16_t>((us > 32767) ? 32767 : us);
  samplePass[sampleCount] = static_cast<int8_t>(currentPass);
  ++sampleCount;
}

// 片道の折り返し・終了に使う黒線検知（相撲と同じ）。
bool touchedLine() {
  return std::abs(robot().stepDeg) >= kLineValidFromDeg && robot().onBlackLine();
}

// ── CSVを吐く ──
// 一度に全部出すと周期タスクが詰まるので、毎周期すこしずつ出す。
int printIndex = -1;  // -1 = まだ見出しを出していない

void printSome() {
  if (printIndex < 0) {
    robot().print("#probe sweeps=%d power=%d maxdeg=%d every=%d\n", kSweepCount, kScanPower,
                  static_cast<int>(kMaxScanDeg), kSampleEveryTicks);
    robot().print("deg,us,mm,pass\n");
    printIndex = 0;
    return;
  }
  for (int n = 0; n < kPrintLinesPerTick && printIndex < sampleCount; ++n, ++printIndex) {
    const int32_t us = sampleUs[printIndex];
    const bool valid = (us > 0 && us <= UltrasonicSensor::kRawMaxUs);
    const int mm = valid ? static_cast<int>(us * UltrasonicSensor::kSoundMmPerUs) : -1;
    robot().print("%d,%d,%d,%d\n", static_cast<int>(sampleDeg[printIndex]),
                  static_cast<int>(us), mm, static_cast<int>(samplePass[printIndex]));
  }
  if (printIndex >= sampleCount) {
    int echo = 0;
    for (int i = 0; i < sampleCount; ++i) {
      if (sampleUs[i] > 0 && sampleUs[i] <= UltrasonicSensor::kRawMaxUs) {
        ++echo;
      }
    }
    robot().print("#done samples=%d echo=%d\n", sampleCount, echo);
  }
}

bool printedAll() {
  return printIndex >= 0 && printIndex >= sampleCount;
}

}  // namespace

void makeSumoProbePlan(Plan& plan) {
  // 探索でまわる向きは相撲と同じ（src/Plans/Sumo.cpp と揃える）
  const int scanPower = robot().leftCourse ? kScanPower : -kScanPower;

  // 1〜2. 相撲と同じ入り方で、測る場所と向きを作る
  plan.step("P1_移動")
      .onStart([] {
        probeZeroDeg = robot().headingDeg;
        sampleCount = 0;
        tickCount = 0;
        printIndex = -1;
      })
      .lineTrace(kMovePower)
      .untilMm(kMoveMm);

  plan.step("P2_姿勢補正")
      .turnTo([] { return probeZeroDeg; });

  // 3. 相撲と同じスイープ。ただし方位は決めず、生の値をためるだけ。
  for (int sweep = 0; sweep < kSweepCount; ++sweep) {
    for (int leg = 0; leg < 2; ++leg) {
      const int pass = sweep * 2 + leg + 1;
      const int power = (leg == 0) ? scanPower : -scanPower;
      char name[32];
      std::snprintf(name, sizeof(name), "P3_計測_%d往復目_%s", sweep + 1,
                    (leg == 0) ? "往路" : "復路");
      plan.step(name)
          .onStart([pass, power] {
            currentPass = pass;
            if (pass == 1) {
              // 目盛りの原点は1回目の往路の始まり。以降の片道も同じ目盛りに重ねる。
              scanOriginDeg = robot().rotatedDeg;
              scanDirSign = (power < 0) ? 1.0 : -1.0;  // .spin は +で右まわり＝rotatedDegは減る
            }
          })
          .spin(power)
          .watch(recordSample)
          .until(touchedLine, "黒線まで振り切った")
          .untilDeg(kMaxScanDeg);
    }
  }

  // 4. 止まったままCSVを吐く。走行は終わり。
  plan.step("P4_CSVを吐く")
      .stay()
      .watch(printSome)
      .until(printedAll, "全部出した")
      .untilSec(120.0);
}

}  // namespace kait
