// 誤差を測る台本。実機がどれだけずれているかを測って、Bluetoothシリアルへ出すだけの台本。
//
// 走らせると「指示した値」と「走行体が表示した値」が並んだ行が出る。その行を
// `make calib` の画面に貼り、メジャーで測った実際の値を入れると、補正値
// （kDistanceScale / kHeadingScale / kSonarBiasMm）を計算して src へ書き戻す。
// 手順は doc/calibration.md。
//
// 測るのは4つ。
//   1. 直進  … 1m進むよう指示して止まり、実際に進んだ距離をメジャーで測る
//   2. 曲がり … 1の最中に向きが何度ずれたか（走行体が自分で測って出す）。
//              straight() が向きを保てているかの確認で、補正値にはしない
//   3. 回転  … その場で2回転するよう指示して止まり、実際の向きを測る
//   4. 距離センサ … 決めた距離に置いた物を何度も読み、ばらつきを出す
//
// 1つ測るたびに止まってセンターボタンを待つ。メジャーで測る時間はここで取る。
#include "Plans.hpp"

#include <cmath>
#include <cstdio>

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 測り方の設定。どれも「測定のしかた」なので、走りには影響しない。
constexpr int kCalibTrials = 3;  // 各測定を何回くり返すか（ばらつきを見るので2回以上）
// 出力を切ってから滑って止まるまで待つ秒数。ここが短いと、まだ動いている途中の値を出してしまう
constexpr double kCalibSettleSec = 0.8;

// 1. 直進。長く走らせるほど倍率が正確に出るが、まっすぐ測れる場所が要る。
constexpr double kCalibStraightMm = 1000.0;  // 進むよう指示する距離 [mm]
constexpr int kCalibStraightPower = 40;      // 本番の走りと同じパワーで測る（滑り方が変わる）

// 3. 回転。2回転させると、1回転ぶんのずれが2倍になって読み取りやすい。
constexpr double kCalibSpinDeg = 720.0;  // 回るよう指示する角度 [度]
constexpr int kCalibSpinPower = 35;      // 実機は35未満だとその場旋回できない（src/Moves.cpp）

// 4. 距離センサ。決めた距離に物を置いてから測る。
constexpr bool kCalibMeasureSonar = true;   // false にすると距離センサの測定を飛ばす
constexpr double kCalibSonarSec = 2.0;      // 1回の測定で読み続ける秒数
constexpr double kCalibSonarPlaceMm = 200.0;  // 物を置く距離 [mm]（ログに出るだけ）
// ═════════════════════════════════════════════════════════════════

// 区間をまたいで覚えておく値（台本の中ではクラスを作らない）。
// 区間が変わると stepMm / stepDeg は0に戻るので、起動からの積算（travelledMm / rotatedDeg）の
// 差で測る。そうすると、出力を切ってから滑って止まるまでのぶんも入る（メジャーも同じ）。
double startTravelledMm = 0.0;
double startRotatedDeg = 0.0;
double startHeadingDeg = 0.0;  // 直進を始めたときの向き。曲がりはこことの差で出す

// 読んだ値のばらつき。1区間ぶんためて、区間の終わりに出す
int sampleCount = 0;
int missCount = 0;  // 値が取れなかった回数（距離センサのエコーなし）
double sampleSum = 0.0;
double sampleSquareSum = 0.0;
double sampleMin = 0.0;
double sampleMax = 0.0;

void resetSamples() {
  sampleCount = 0;
  missCount = 0;
  sampleSum = 0.0;
  sampleSquareSum = 0.0;
  sampleMin = 0.0;
  sampleMax = 0.0;
}

void addSample(double value) {
  if (sampleCount == 0 || value < sampleMin) sampleMin = value;
  if (sampleCount == 0 || value > sampleMax) sampleMax = value;
  ++sampleCount;
  sampleSum += value;
  sampleSquareSum += value * value;
}

double sampleMean() {
  return sampleCount > 0 ? sampleSum / sampleCount : 0.0;
}

// 標準偏差。値が1つしかないときは0（ばらつきが分からないので0として出す）
double sampleSd() {
  if (sampleCount < 2) return 0.0;
  const double mean = sampleMean();
  const double variance = sampleSquareSum / sampleCount - mean * mean;
  return variance > 0.0 ? std::sqrt(variance) : 0.0;
}

// 「測り終わったので、メジャーで測ってからセンターボタンを押す」区間。
// 押下と離すのを別の区間にするので、長押しで次の待ちまで進んでしまうことがない。
void addButtonWait(Plan& plan, const char* name) {
  plan.step(name).stay().until([] { return robot().button.isCenterPressed(); }, "ボタンが押された");
  plan.step("_ボタンを離す").stay().until([] { return !robot().button.isCenterPressed(); },
                                         "ボタンが離された");
}

}  // namespace

void makeCalibPlan(Plan& plan) {
  plan.step("0_はじめに").stay().onStart([] {
    robot().print("── 誤差の測定をはじめます（doc/calibration.md）──\n");
    robot().print("測定が1つ終わるたびに止まります。メジャーで測ってからセンターボタンを押してください。\n");
    robot().display.showChar('C');
  }).untilSec(0.5);

  for (int trial = 1; trial <= kCalibTrials; ++trial) {
    char name[32];

    // ── 1. 直進（と、その最中の曲がり） ──
    std::snprintf(name, sizeof(name), "%d_直進", trial);
    plan.step(name)
        .onStart([] {
          startTravelledMm = robot().travelledMm;
          startHeadingDeg = robot().headingDeg;
        })
        .straight(kCalibStraightPower)
        .untilMm(kCalibStraightMm);

    // 出力を切っても滑って進む。止まりきってから読む（メジャーも止まった位置で測るので）
    std::snprintf(name, sizeof(name), "%d_直進の停止待ち", trial);
    plan.step(name).stay().untilSec(kCalibSettleSec);

    std::snprintf(name, sizeof(name), "%d_直進の結果", trial);
    plan.step(name).stay().onStart([trial] {
      const double shownMm = robot().travelledMm - startTravelledMm;
      const double veerDeg = normalizeDeg(robot().headingDeg - startHeadingDeg);
      // この1行を make calib の画面に貼る（実際に進んだ距離はメジャーで測って画面に入れる）
      // scale は測ったときに入っていた補正倍率。これが無いと、補正を入れたあとに
      // 同じログを計算し直したとき、倍率を二重に掛けてしまう。
      robot().print("CALIB dist trial=%d cmdMm=%.1f shownMm=%.1f veerDeg=%.1f scale=%.6f\n", trial,
                    kCalibStraightMm, shownMm, veerDeg, robot().distanceScale());
      robot().print("  メジャーで実際に進んだ距離を測ってください。\n");
    }).untilSec(0.1);
    addButtonWait(plan, "_直進の実測待ち");

    // ── 3. その場回転 ──
    std::snprintf(name, sizeof(name), "%d_回転", trial);
    plan.step(name)
        .onStart([] { startRotatedDeg = robot().rotatedDeg; })
        .spin(kCalibSpinPower)
        .untilDeg(kCalibSpinDeg)
        .untilSec(20.0);

    std::snprintf(name, sizeof(name), "%d_回転の停止待ち", trial);
    plan.step(name).stay().untilSec(kCalibSettleSec);

    std::snprintf(name, sizeof(name), "%d_回転の結果", trial);
    plan.step(name).stay().onStart([trial] {
      const double shownDeg = std::abs(robot().rotatedDeg - startRotatedDeg);
      robot().print("CALIB spin trial=%d cmdDeg=%.1f shownDeg=%.1f scale=%.6f\n", trial,
                    kCalibSpinDeg, shownDeg, robot().headingScale());
      robot().print("  実際に回った角度（床の印との差）を測ってください。\n");
    }).untilSec(0.1);
    addButtonWait(plan, "_回転の実測待ち");

    // ── 4. 距離センサ。DISTL と TRAW は混ぜると切替に50msかかるので、区間を分ける ──
    if (!kCalibMeasureSonar) {
      addButtonWait(plan, "_次の回へ");
      continue;
    }

    std::snprintf(name, sizeof(name), "%d_距離センサDISTL", trial);
    plan.step(name)
        .stay()
        .onStart([] {
          resetSamples();
          robot().print("距離センサの前 %.0fmm に物を置いてください（そのまま測ります）。\n",
                        kCalibSonarPlaceMm);
        })
        .watch([] {
          const int32_t mm = robot().sonar.getDistance();  // 取れないときは -1
          if (mm >= 0) {
            addSample(mm);
          } else {
            ++missCount;
          }
        })
        .untilSec(kCalibSonarSec);

    std::snprintf(name, sizeof(name), "%d_DISTLの結果", trial);
    plan.step(name).stay().onStart([trial] {
      robot().print("CALIB sonar trial=%d mode=DISTL trueMm=%.1f n=%d miss=%d mean=%.1f min=%.1f "
                    "max=%.1f sd=%.1f\n",
                    trial, kCalibSonarPlaceMm, sampleCount, missCount, sampleMean(), sampleMin,
                    sampleMax, sampleSd());
    }).untilSec(0.1);

    std::snprintf(name, sizeof(name), "%d_距離センサTRAW", trial);
    plan.step(name)
        .stay()
        .onStart([] { resetSamples(); })
        .watch([] {
          const double mm = robot().sonar.getRawDistance();  // 取れないときは -1
          if (mm >= 0.0) {
            addSample(mm);
          } else {
            ++missCount;
          }
        })
        .untilSec(kCalibSonarSec);

    std::snprintf(name, sizeof(name), "%d_TRAWの結果", trial);
    plan.step(name).stay().onStart([trial] {
      robot().print("CALIB sonar trial=%d mode=TRAW trueMm=%.1f n=%d miss=%d mean=%.1f min=%.1f "
                    "max=%.1f sd=%.1f\n",
                    trial, kCalibSonarPlaceMm, sampleCount, missCount, sampleMean(), sampleMin,
                    sampleMax, sampleSd());
    }).untilSec(0.1);
    addButtonWait(plan, "_次の回へ");
  }

  plan.step("9_おわり").stay().onStart([] {
    robot().stop();
    robot().print("── 測定おわり。CALIB の行を make calib の画面に貼ってください ──\n");
    robot().display.scrollText("CE", 100);  // Calibration End
  }).untilSec(1.0);
}

}  // namespace kait
