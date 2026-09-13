// ET相撲の台本。doc/sumo.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <cmath>
#include <cstdio>

#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせるのはここだけ ═══════════════════════════════════════
// 1. 移動（ライントレース）
constexpr int kMovePower = 40;
constexpr double kMoveMm = 100.0;

// 3. ボトル探索（その場で「回る → 止まって距離センサを見る」をくり返す）
constexpr int kScanPower = 25;
constexpr double kScanStepDeg = 30.0;   // 1回に回る角度
constexpr double kMaxScanDeg = 180.0;   // ここまで回っても見つからなければあきらめる
constexpr double kPauseSec = 0.3;       // 回るのをやめて距離センサを見る時間
constexpr double kBottleMm = 200.0;     // これより近ければボトルがあるとみなす
// 何周期続けて近くに見えたら「発見」とするかは src/Moves.cpp の kSonarHits（既定2）
constexpr double kIgnoreLineBelowDeg = 20.0;  // 開始直後は黒線を無視する（まだ右ラインの上）
constexpr double kLineMarginDeg = 10.0;       // 回りきる直前も黒線を無視する

// 5. ボトルへの接近
constexpr int kApproachPower = 35;
constexpr double kApproachStopMm = 80.0;  // 距離センサでここまで近づいたら止まる
constexpr double kApproachMaxMm = 400.0;  // 距離センサが不安定なときの保険

// 7. 押し出し
constexpr int kPushPower = 40;
// ═════════════════════════════════════════════════════════════════════

// 区間をまたいで使う値はここに置く。
double sumoZeroDeg = 0.0;   // 相撲の基準の向き（団子の青の上で、黒ラインに沿って前を向いた向き）
double scanStartDeg = 0.0;  // 探索を始めたときの robot().rotatedDeg
bool bottleFound = false;   // ボトルを見つけた
bool lineHit = false;       // 探索中に黒線を踏んだ
double bottleDeg = 0.0;     // ボトルを見つけたときの向き

bool onBlackLine() {
  return robot().color.getReflection() <= robot().targetBrightness;
}

// 探索を始めてから回った量[度]。rotatedDeg は±180で折り返さない積算値なので、
// 180度ちょうどまで比べられる。
double scannedDeg() {
  return std::abs(robot().rotatedDeg - scanStartDeg);
}

// 探索中に黒線を踏んだか。開始直後（まだ右ラインの上）と、回りきる直前は見ない。
bool touchedLine() {
  const double turned = scannedDeg();
  lineHit = turned >= kIgnoreLineBelowDeg && turned <= kMaxScanDeg - kLineMarginDeg && onBlackLine();
  return lineHit;
}

// 見つけたか黒線を踏んだら、探索の残りの区間は飛ばす
bool scanOver() {
  return bottleFound || lineHit;
}

}  // namespace

void makeSumoPlan(Plan& plan) {
  // Lコース=+1 / Rコース=-1。フィールドがLコースと線対称なので、
  // 向きにこの符号を掛けるだけで両コースに対応できる。
  const double side = robot().leftCourse ? 1.0 : -1.0;

  // 探索はLコースなら左まわり、Rコースなら右まわり（.spin は +で右まわり）
  const int scanPower = robot().leftCourse ? -kScanPower : kScanPower;

  // ボトルが見つからなかったら、以降の区間は飛ばして終わる。
  // （見つからないまま押し出しに行くと、ボトルのない方向へ突っ込むため）
  auto notFound = [] { return !bottleFound; };

  // 1. 団子の青（ETラリーの終了位置）から、決めた距離だけライントレースする。
  //    団子は右ラインの丸マーカー4つ（上から青・赤・黄・緑）で、その一番上の青から始める。
  //    走り出す時の向きを相撲の基準（前方＝灰色の円の方向）として覚える。turnTo は
  //    起動時からの絶対角度なので、以降の向きはここからの相対で与える
  //    （ラリーから続けて走っても、青に置いて単体で起動しても同じに動く）。
  //    前の走行の探索結果が残っていると3の区間が飛ばされるので、ここで消しておく
  //    （skipIf は区間の開始より前に見られるため、3の onStart では間に合わない）。
  plan.step("1_移動")
      .onStart([] {
        sumoZeroDeg = robot().headingDeg;
        bottleFound = false;
        lineHit = false;
      })
      .lineTrace(kMovePower)
      .untilMm(kMoveMm);

  // 2. 黒ラインと平行（基準の向き）に向き直る
  plan.step("2_姿勢補正")
      .turnTo([] { return sumoZeroDeg; });

  // 3. その場で回りながらボトルを探す。
  //    「30度回る → 止まって距離センサを見る」を180度ぶん区間として並べる。
  //    見つけたか黒線を踏んだら、残りの区間は skipIf で飛ばす。
  //    180度回っても見つからなければ bottleFound は false のまま（4以降も飛ぶ）。
  const int scanSteps = static_cast<int>(kMaxScanDeg / kScanStepDeg);
  for (int k = 1; k <= scanSteps; ++k) {
    const double endDeg = kScanStepDeg * k;

    char turnName[32];
    std::snprintf(turnName, sizeof(turnName), "3_探索_旋回%d", k);
    char lookName[32];
    std::snprintf(lookName, sizeof(lookName), "3_探索_監視%d", k);

    Step& turn = plan.step(turnName).skipIf(scanOver);
    if (k == 1) {
      turn.onStart([] { scanStartDeg = robot().rotatedDeg; });  // ここから回った量を数える
    }
    turn.spin(scanPower)
        .until(touchedLine, "黒線を踏んだ（未発見）")
        .until([endDeg] { return scannedDeg() >= endDeg; }, "決めた角度まで回った");

    // 止まったまま距離センサを見る。見つけた周期の向きが bottleDeg に残る。
    plan.step(lookName)
        .skipIf(scanOver)
        .stay()
        .watch([] { bottleDeg = robot().headingDeg; })
        .untilNear(kBottleMm, bottleFound)
        .untilSec(kPauseSec);
  }

  // 4. 見つけた向きへ向き直る
  plan.step("4_向き直り")
      .skipIf(notFound)
      .turnTo([] { return bottleDeg; });

  // 5. ボトルへまっすぐ近づく。本命は距離センサ、保険が走行距離。
  plan.step("5_接近")
      .skipIf(notFound)
      .straight(kApproachPower)
      .untilNear(kApproachStopMm)
      .untilMm(kApproachMaxMm);

  // 6. 押し出す方向（コースの左側＝基準から90度）へ向き直る
  plan.step("6_押出姿勢")
      .skipIf(notFound)
      .turnTo([side] { return sumoZeroDeg + side * 90.0; });

  // 7. 黒ラインに届くまで押し出す
  plan.step("7_押出")
      .skipIf(notFound)
      .straight(kPushPower)
      .untilBlackLine();

  // TODO: 3でボトルが見つからなかったときの代替フロー（円の総当たり走査）は未実装。
  //       いまは4以降を飛ばして走行を終える。
}

}  // namespace kait
