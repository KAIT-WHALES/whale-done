// ET相撲の台本。doc/sumo.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <cmath>

#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 1. 移動（ライントレース）
constexpr int kMovePower = 30;
constexpr double kMoveMm = 190.0;

// 3. ボトル探索（黒線に挟まれた180度を、止まらず旋回しながら1往復する）
// 旋回は遅いほどソナーがボトルに滞在する時間が延びて、凹みが厚く出る。
// ただし25はその場旋回の動き出し（実機で確かめた不感帯）ちょうどで、
// 下げすぎると片輪だけ動く／まったく回らない。30はその少し上。
constexpr int kScanPower = 30;
constexpr double kMaxScanDeg = 180.0;   // 片道の上限。黒線が来なければここで折り返す／終える
// 探索中の距離はTRAW（getRawDistance）で読む。DISTLは弱いエコーを-1に落とすので、
// 曲面で黒ラベルのボトルが見えないことがある。
// TRAW換算のmmは実測とのずれが大きいので、絶対値のしきい値で「近い／遠い」を判定しない。
// ここで使うのは、同じ往復のサンプルどうしの比較（いちばん近い帯はどこか）だけ。
constexpr double kDetectMaxMm = 700.0;  // これより遠いエコーは土俵の外（壁など）とみなして捨てる
// 黒線を「片道ぶん回りきった合図」として認めはじめる角度。
// 探索を始める時点で走行体は黒線の上にいて、その場旋回でカラーセンサが描くのは
// 回転中心のまわりの小さな円なので、少し回ったくらいではまだ線の上＝黒のまま。
// ここが小さいと出だしで即座に成立してしまう。片道は180度なので、
// その手前まで回ってからでないと合図として受け付けない。
constexpr double kLineValidFromDeg = 120.0;

// 3. 凹み（＝ボトル）の切り出し。sumo-probe-detect の findDentCenter と同じ手順。
// ソナーのビームには幅があるので、ボトルは角度方向に幅のある「凹み」として現れる。
// 最小値の角度をそのまま採ると、平らな凹みの底では最初に当たったサンプル（＝手前の端）が
// 選ばれて中心から大きくずれる（あちらの実測で40度に置いたボトルが23度と出ていた）。
constexpr double kDentTolMm = 5.0;  // 最短距離からこの差までを「凹みの底」とみなす
constexpr int kDentGapDeg = 8;      // これ未満の切れ目は同じ凹みとして繋ぐ

// 3. 向き直る角度の補正[度]。プラスで左へ、マイナスで右へ寄せる（headingDeg と同じ向き）。
// ソナーの取付角と走行体の正面のずれを吸収する。実機で左へ5度行き過ぎたので -5。
// 機体に固定のずれなので、探索を左右どちらにまわしても、L/Rコースどちらでも同じだけ効く。
// （L/Rで逆にズレるなら原因は取付角ではなく探索方向がらみなので、
//   scanDirSign を掛けて反転させる形に変えること）
constexpr double kBearingOffsetDeg = -5.0;

// 4. ボトルへの接近
constexpr int kApproachPower = 60;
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
constexpr double kCrossLineMm = 50.0;
constexpr double kDownstreamDeg = 180.0;  // 下流（ガレージ側）＝基準の真後ろ
// ═════════════════════════════════════════════════════════════════

// 区間をまたいで使う値はここに置く。
double sumoZeroDeg = 0.0;  // 相撲の基準の向き（団子の青の上で、黒ラインに沿って前を向いた向き）
bool bottleFound = false;  // ボトルを見つけた

// ── 探索の記録 ──
// 0〜180度を1度刻みのビンで覆い、その角度で見えた最短距離[mm]を残す（-1 は見えなかった）。
// 往路と復路が同じ目盛りに重なるので、1往復ぶんが自然に合わさる。
constexpr int kScanBins = static_cast<int>(kMaxScanDeg) + 1;
double scanBinMm[kScanBins];
double scanOriginDeg = 0.0;     // 往路を始めたときの robot().rotatedDeg
double scanDirSign = 1.0;       // 探索でまわる向き（rotatedDeg が増える向きなら +1）
double bottleBearingDeg = 0.0;  // 見つけたボトルの方位（基準からの角度。探索方向が正）
double bottleDistanceMm = -1.0; // その凹みの最短距離[mm]（ログ用）

// 探索を始めてから振った角度[度]。往路も復路も同じ目盛りで見る（0＝基準の向き、180＝真後ろ）。
double scanBearing() {
  return scanDirSign * (robot().rotatedDeg - scanOriginDeg);
}

// 毎周期の記録。いま向いている角度のビンに、見えた距離のうち最短のものを残す。
void recordScan() {
  const double mm = robot().sonar.getRawDistance();
  if (mm < 0.0 || mm > kDetectMaxMm) {
    return;  // エコーなし、または土俵の外
  }
  const int bin = static_cast<int>(std::lround(scanBearing()));
  if (bin < 0 || bin >= kScanBins) {
    return;  // 行き過ぎ・戻り過ぎ
  }
  if (scanBinMm[bin] < 0.0 || mm < scanBinMm[bin]) {
    scanBinMm[bin] = mm;
  }
}

// 往復ぶんの記録から、いちばん幅の広い凹みの中心を方位として決める。
// 見つからなければ bottleFound は false のまま（以降の区間は skipIf で飛ぶ）。
void decideBottleBearing() {
  bottleFound = false;
  bottleBearingDeg = 0.0;
  bottleDistanceMm = -1.0;

  double nearest = -1.0;
  for (int bin = 0; bin < kScanBins; ++bin) {
    if (scanBinMm[bin] >= 0.0 && (nearest < 0.0 || scanBinMm[bin] < nearest)) {
      nearest = scanBinMm[bin];
    }
  }
  if (nearest < 0.0) {
    robot().print("  探索: 何も見えなかった（未発見）\n");
    return;
  }

  // 「凹みの底にいる」ビンだけを見て、いちばん角度幅の広い連続区間を採る。
  const double limit = nearest + kDentTolMm;
  int bestStart = -1;
  int bestEnd = -1;
  int currentStart = -1;
  int currentEnd = -1;
  for (int bin = 0; bin < kScanBins; ++bin) {
    if (scanBinMm[bin] < 0.0 || scanBinMm[bin] > limit) {
      continue;
    }
    if (currentStart < 0 || bin - currentEnd > kDentGapDeg) {
      currentStart = bin;  // 離れていたら別の凹み
    }
    currentEnd = bin;
    if (bestStart < 0 || (currentEnd - currentStart) > (bestEnd - bestStart)) {
      bestStart = currentStart;
      bestEnd = currentEnd;
    }
  }
  if (bestStart < 0) {
    robot().print("  探索: 凹みを切り出せなかった（未発見）\n");
    return;
  }

  bottleFound = true;
  bottleBearingDeg = (bestStart + bestEnd) / 2.0;
  bottleDistanceMm = nearest;
  robot().print("  探索: 凹みの中心 %d度 幅 %d度 最短 %dmm\n",
                static_cast<int>(bottleBearingDeg), bestEnd - bestStart,
                static_cast<int>(bottleDistanceMm));
}

// 片道の折り返し・終了に使う黒線検知。
// 走行体は黒線の上でその場旋回するので、カラーセンサは回転中心のまわりの小さな円を描く。
// 180度ぶん回るとセンサは同じ線の反対側へ戻ってくる。つまり黒線を踏んだ時点が
// ちょうど片道ぶん（≒180度）にあたる。
// ただし出だしもまだ線の上（黒）なので、角度と黒線の**両方**がそろって初めて認める。
bool touchedLine() {
  return std::abs(robot().stepDeg) >= kLineValidFromDeg && robot().onBlackLine();
}

}  // namespace

void makeSumoPlan(Plan& plan) {
  // Lコース=-1 / Rコース=+1。フィールドがLコースと線対称なので、
  // 向きにこの符号を掛けるだけで両コースに対応できる。
  const double side = robot().courseSign();

  // 探索はLコースなら左まわり、Rコースなら右まわり（.spin は +で右まわり）
  const int scanPower = robot().leftCourse ? kScanPower : -kScanPower;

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

  // 3. 止まらずに旋回し続けながらTRAWで1往復ぶん見渡す（sumo-probe-detect と同じ形）。
  //    見つけた瞬間に止まるのではなく、往復ぶんを全部記録してから方位を決める。
  //    ボトルはビーム幅のぶん「角度方向に幅のある凹み」として現れるので、
  //    最初に当たった角度（＝凹みの手前の端）ではなく、凹みの中心へ向かう。
  plan.step("3_探索_往路")
      .onStart([scanPower] {
        for (int bin = 0; bin < kScanBins; ++bin) {
          scanBinMm[bin] = -1.0;
        }
        scanOriginDeg = robot().rotatedDeg;
        scanDirSign = (scanPower < 0) ? 1.0 : -1.0;  // .spin は +で右まわり＝rotatedDegは減る
      })
      .spin(scanPower)
      .watch(recordScan)
      .until(touchedLine, "黒線まで振り切った（折り返す）")
      .untilDeg(kMaxScanDeg);

  // 3. 復路。同じ目盛りへ重ねて記録するので、往路で薄かった角度も埋まる。
  plan.step("3_探索_復路")
      .spin(-scanPower)
      .watch(recordScan)
      .until(touchedLine, "黒線まで戻った（探索おわり）")
      .untilDeg(kMaxScanDeg);

  // 3. 往復ぶんの記録から凹みの中心を決めて、そこへ向き直る。
  //    見つからなかったときは基準の向きに戻すだけ（4以降は skipIf で飛ぶ）。
  plan.step("3_探索_方位へ向く")
      .onStart(decideBottleBearing)
      .turnTo([] { return sumoZeroDeg + scanDirSign * bottleBearingDeg + kBearingOffsetDeg; });

  // 4. ボトルへまっすぐ近づく。3で凹みの中心を向いているので実測距離（DISTL）で止まれる。
  //    本命は距離センサ、保険が走行距離。
  plan.step("4_接近")
      .skipIf(notFound)
      .straight(kApproachPower)
      .untilClose(kApproachStopMm)
      .untilMm(kApproachMaxMm);

  // 5. 押し出す方向（コースの左側＝基準から90度）へ向き直る
  plan.step("5_押出姿勢")
      .skipIf(notFound)
      .turnTo([side] { return sumoZeroDeg + side * 130.0; });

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
      .turnTo([side] { return sumoZeroDeg - side * -90.0; });

  plan.step("7_未発見_左ラインへ渡る")
      .skipIf(found)
      .straight(kCrossFieldPower)
      .untilBlackLine(kLeaveRightLineMm)  // 左ラインを検知
      .untilMm(kCrossFieldMaxMm);

  // 8〜9. ライン復帰。ゴールへはLコースなら右エッジ（Rコースは左エッジ）をなぞって下る。
  //    6・7は左ラインの手前側の縁で止まるので、そのまま向き直るとセンサは手前側（左エッジ側）に
  //    落ちる。先に線を越えてから下流へ向き直り、センサを線の向こう側（右エッジ側）に置く。
  //    ここで終わり、makeGoalPlan へ渡す。
  plan.step("8_線を越える")
      .straight(kCrossLinePower)
      .untilMm(kCrossLineMm);

  plan.step("9_下流へ向く")
      .turnTo([] { return sumoZeroDeg + kDownstreamDeg; });
}

}  // namespace kait
