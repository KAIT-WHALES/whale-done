// ET相撲の台本。doc/sumo.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせるのはここだけ ═══════════════════════════════════════
// 1. 移動（ライントレース）
constexpr int kMovePower = 40;
constexpr double kMoveMm = 100.0;

// 3. ボトル探索（止まらず旋回し続けながらTRAWで探す。実機で確かめた方式）
constexpr int kScanPower = 30;
constexpr double kMaxScanDeg = 180.0;   // ここまで回っても見つからなければあきらめる
constexpr double kBottleMm = 200.0;     // これより近ければボトルがあるとみなす
// 何周期続けて近くに見えたら「発見」とするかは src/Moves.cpp の kSonarHits
constexpr double kIgnoreLineBelowDeg = 20.0;  // 開始直後は黒線を無視する（まだ右ラインの上）
constexpr double kLineMarginDeg = 10.0;       // 回りきる直前も黒線を無視する

// 4. ボトルへの接近
constexpr int kApproachPower = 35;
constexpr double kApproachStopMm = 60.0;  // 距離センサでここまで近づいたら止まる（目標50mm+余裕10mm）
constexpr double kApproachMaxMm = 400.0;  // 距離センサが不安定なときの保険

// 6. 押し出し
constexpr int kPushPower = 40;

// 7〜9. ライン復帰（ゴールへ向かうため、左ラインの右エッジに乗る）
constexpr int kCrossFieldPower = 40;
constexpr double kLeaveRightLineMm = 50.0;  // 未発見時、右ラインから離れるまでは黒線を見ない
// ponytail: 右ラインから左ラインまでの距離が未実測のための保険。試走会で実測して差し替える。
constexpr double kCrossFieldMaxMm = 590.0;
constexpr int kCrossLinePower = 30;
// ponytail: カラーセンサと回転中心の距離が未実測のための暫定値（その距離＋線幅＋余裕のつもり）。
// 下流へ向き直ったときセンサが線の向こう側（白）に来る長さにする。短すぎると手前側に落ちて
// 右エッジを拾えない（なぞると線から離れていく）ので、迷ったら長めにする。
constexpr double kCrossLineMm = 24.0;
constexpr double kDownstreamDeg = 180.0;  // 下流（ガレージ側）＝基準の真後ろ
// 向き直りの保険。turnTo は目標に着くまで終わらないので、車輪が引っかかると以降が巻き添えになる。
constexpr double kTurnMaxSec = 5.0;
// ═════════════════════════════════════════════════════════════════════

// 区間をまたいで使う値はここに置く。
double sumoZeroDeg = 0.0;  // 相撲の基準の向き（団子の青の上で、黒ラインに沿って前を向いた向き）
bool bottleFound = false;  // ボトルを見つけた

bool onBlackLine() {
  return robot().color.getReflection() <= robot().targetBrightness;
}

// 探索中に黒線を踏んだか。開始直後（まだ右ラインの上）と、回りきる直前は見ない。
bool touchedLine() {
  const double turned = std::abs(robot().stepDeg);
  return turned >= kIgnoreLineBelowDeg && turned <= kMaxScanDeg - kLineMarginDeg && onBlackLine();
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
  //    前の走行の探索結果が残っていると3が飛ばされるので、ここで消しておく。
  plan.step("1_移動")
      .onStart([] {
        sumoZeroDeg = robot().headingDeg;
        bottleFound = false;
      })
      .lineTrace(kMovePower)
      .untilMm(kMoveMm);

  // 2. 黒ラインと平行（基準の向き）に向き直る
  plan.step("2_姿勢補正")
      .turnTo([] { return sumoZeroDeg; });

  // 3. 止まらずに旋回し続けながらTRAWでボトルを探す。
  //    見つけた時点で旋回を止め、そのまま4のアプローチへ渡す
  //    （旋回を続けながら検知するので、止まった時点ですでにボトルの正面を向いている）。
  //    黒線を踏んだら未発見として終わる。180度回っても見つからなければ
  //    bottleFound は false のまま（4以降も skipIf で飛ぶ）。
  plan.step("3_探索")
      .spin(scanPower)
      .until(touchedLine, "黒線を踏んだ（未発見）")
      .untilNear(kBottleMm, bottleFound)
      .untilDeg(kMaxScanDeg);

  // 4. ボトルへまっすぐ近づく。本命は距離センサ、保険が走行距離。
  plan.step("4_接近")
      .skipIf(notFound)
      .straight(kApproachPower)
      .untilNear(kApproachStopMm)
      .untilMm(kApproachMaxMm);

  // 5. 押し出す方向（コースの左側＝基準から90度）へ向き直る
  plan.step("5_押出姿勢")
      .skipIf(notFound)
      .turnTo([side] { return sumoZeroDeg + side * 90.0; });

  // 6. 黒ラインに届くまで押し出す
  plan.step("6_押出")
      .skipIf(notFound)
      .straight(kPushPower)
      .untilBlackLine();

  // TODO: 3でボトルが見つからなかったときの代替フロー（円の総当たり走査）は未実装。
  //       いまは4〜6を飛ばし、7で押し出しの代わりに左ラインまで渡ってゴールへ向かう。

  // 7. ボトルが見つからなかったときは、押し出しの代わりに左ラインまで渡る
  //    （ゴールは左ラインの先にあるので、見つからなくてもゴールへは向かう）。
  //    右ラインの上から出るので、離れるまでは黒線を見ない。
  auto found = [] { return bottleFound; };
  plan.step("7_未発見_左ラインへ向く")
      .skipIf(found)
      .turnTo([side] { return sumoZeroDeg + side * 90.0; })
      .untilSec(kTurnMaxSec);

  plan.step("7_未発見_左ラインへ渡る")
      .skipIf(found)
      .straight(kCrossFieldPower)
      .until([] { return robot().stepMm >= kLeaveRightLineMm && onBlackLine(); }, "左ラインを検知")
      .untilMm(kCrossFieldMaxMm);

  // 8〜9. ライン復帰。ゴールへはLコースなら右エッジ（Rコースは左エッジ）をなぞって下る。
  //    6・7は左ラインの手前側の縁で止まるので、そのまま向き直るとセンサは手前側（左エッジ側）に
  //    落ちる。先に線を越えてから下流へ向き直り、センサを線の向こう側（右エッジ側）に置く。
  //    ここで終わり、makeGoalPlan へ渡す。
  plan.step("8_線を越える")
      .straight(kCrossLinePower)
      .untilMm(kCrossLineMm);

  plan.step("9_下流へ向く")
      .turnTo([] { return sumoZeroDeg + kDownstreamDeg; })
      .untilSec(kTurnMaxSec);
}

}  // namespace kait
