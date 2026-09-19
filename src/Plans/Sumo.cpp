// ET相撲の台本。doc/sumo.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <cmath>

#include "Plans.hpp"
#include "SumoField.hpp"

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
constexpr double kDetectMaxMm = 1000.0;  // これより遠いエコーはコースの外（壁など）とみなして捨てる

// 黒線を「片道ぶん回りきった合図」として認めはじめる角度。
// 探索を始める時点で走行体は黒線の上にいて、その場旋回でカラーセンサが描くのは
// 回転中心のまわりの小さな円なので、少し回ったくらいではまだ線の上＝黒のまま。
// ここが小さいと出だしで即座に成立してしまう。片道は180度なので、
// その手前まで回ってからでないと合図として受け付けない。
constexpr double kLineValidFromDeg = 120.0;

// 3. 緑エリアの装飾品よけ。競技規約5.2.1により、緑色のエリアには実行委員会が装飾品
// （名産品・スポンサー看板など）を不定の置き方で設置する。団子の先端から見渡すと
// 土俵の向こうの装飾品まで見通せてしまい、土俵の向こう端のボトルより近く出ることがある。
// 落とすのは**緑エリアに落ちるエコーだけ**（src/Plans/SumoField.hpp）。土俵の中だけに
// 絞ると、寸法や距離のわずかなずれで本物のボトルまで落ちてしまうため。
//
// ここより手前の方位に、緑エリアの障害物が見える。実機のログで、
//  * 方位0〜45度はほぼ全サンプルでエコーが返り、平らな面1枚で説明がつく。
//    ボトルのような凹みではない
//  * 方位46度以降はエコー無し
// 以前はこの範囲を角度で丸ごと落としていたが、それだと障害物より手前に置かれた
// ボトルまで捨ててしまう（面は方位30度あたりから奥へ逃げていくので、そのぶん損が出る）。
// いまは下の面の式で「面より奥だけ」を落とす。
constexpr double kObstacleMaxBearingDeg = 46.0;
// 緑エリアの障害物の手前の面。回転中心からの垂線[mm]と、その垂線の向き[度]。
// 実機のログを tools/greenfilter/greenfilter.py に食わせると、この2つが出る。
//   2026-09-19 緑エリアに壁を置いて計測: d(θ)=417/cos(max(0,θ−19度))−90
//   平均誤差2.2mm、n=47。0〜46度のエコー228件を228件とも落とす
// ⚠️ 面はソナーの**読みそのまま**の空間で持つ（kRawToFieldMm を掛けない）。
//    当てはめの元になったログが読みの空間だから。
constexpr double kObstacleFaceMm = 417.0;
constexpr double kObstacleTiltDeg = 19.0;
// 敷居を面より手前に倒す量。当てはめた式は実測の面より数mm遠くへ出ることがあり
// （上のログで最大+5.0mm）、そのぶんと置き方のばらつきを吸う。
// 大きくするほど障害物は確実に落ちるが、その手前のボトルを探せる範囲が狭くなる。
constexpr double kObstacleMarginMm = 15.0;
// ここから先は緑エリアの境目を見ない（そちら側の境目は658mm以上先で、下の上限より遠い）。
constexpr double kScanFreeBearingDeg = 70.0;
// どの方位でも、これより遠いエコーは見ない。土俵の向こう端でもソナーの読みは360mm前後なので、
// ここまで離れたものは土俵のボトルではない（コースの外の壁・人・向こう側の装飾品）。
constexpr double kScanFarLimitMm = 600.0;
// その間は白エリアの中だけ見る。境目のこれだけ手前で切る
// （装飾品が境目ぎりぎりに置かれた場合と、停止位置のずれのぶん）。
// 境目ちょうどに置かれた装飾品は、斜めから見ると「境目を横切る点」より手前の面が見える
// （丸みのぶん）。シミュレータの装飾品（φ120mm）で13mmほど手前に出たので、そこを見込む。
// 広げすぎると、TRAWが遠めに読んだとき本物のボトルが落ちる。予算は
// 「土俵の向こう端と境目の差」－ここ で、make test の test_sumo_field が残りを表示する。
constexpr double kGreenMarginMm = 25.0;
// ponytail: 走行体の取付寸法が未実測のための暫定値（tools/sim/World.cpp と同じ値）。
// 実機で車軸の中心からそれぞれの距離を測って差し替える。
constexpr double kColorSensorAheadMm = 70.0;  // 回転中心からカラーセンサまで（前が正）
constexpr double kSonarAheadMm = 90.0;        // 回転中心からソナーまで（前が正）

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
constexpr double kBearingOffsetDeg = -5.5;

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

// 探索地点（その場旋回の回転中心）は、青マーカーから見て何mm前か。
// 1_移動 は「カラーセンサが右ラインの終端に来るところ」で止まる（実機でそう合わせてある）。
// 回転中心はカラーセンサの kColorSensorAheadMm ぶん後ろなので、差し引きがこの値になる。
// ⚠️ kMoveMm を変えて止まる場所が動いたら、ここも合わせること（kMoveMm から計算していない。
//    走り出しの置き方しだいで、同じ kMoveMm でも止まる場所が変わるため）。
//    シミュレータはカラーセンサを青マーカーに置いて kMoveMm ぶん走るので、実機より
//    57mmほど手前で振る。それでも土俵は方位の窓に収まる。
constexpr double kScanCenterAheadMm = sumofield::kLineEndAheadMm - kColorSensorAheadMm;

// getRawDistance() が返す「mm」を、コースの実寸[mm]に直す係数。
// TRAW[µs]→mm の物理は 343/2000。UltrasonicSensor::kSoundMmPerUs には実機合わせで
// 別の値が入っていることがあるので、コースの寸法と比べる前に物理の換算へ戻す
// （kSoundMmPerUs が 343/2000 のままなら 1.0 になって何も起きない）。
// ⚠️ 試走で確かめること：土俵の向こう端（ソナーの読みで実寸 約360mm）に置いたボトルが
//    「白エリアの中に凹みが無かった」で落ちるなら、この換算か取付寸法が実機と合っていない。
constexpr double kRawToFieldMm = (343.0 / 2000.0) / UltrasonicSensor::kSoundMmPerUs;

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
    return;  // エコーなし、または遠すぎる
  }
  const int bin = static_cast<int>(std::lround(scanBearing()));
  if (bin < 0 || bin >= kScanBins) {
    return;  // 行き過ぎ・戻り過ぎ
  }
  if (scanBinMm[bin] < 0.0 || mm < scanBinMm[bin]) {
    scanBinMm[bin] = mm;
  }
}

// そのビンのエコーを数に入れてよいか。
// filter=true なら、緑エリアに落ちるエコー（＝装飾品やその向こうの壁）を落とす。
// false なら記録をそのまま見る（診断用）。
bool binIsCandidate(int bin, bool filter) {
  if (scanBinMm[bin] < 0.0) {
    return false;
  }
  if (!filter) {
    return true;
  }
  const double bearingDeg = static_cast<double>(bin);
  // 緑エリアの障害物。当てはめた面より奥は、障害物そのものか、その陰。
  // ソナーの読みそのままで見る（面をその空間で持っているため）。
  if (sumofield::isGreenObstacle(kSonarAheadMm, bearingDeg, scanBinMm[bin],
                                 kObstacleMaxBearingDeg, kObstacleFaceMm, kObstacleTiltDeg,
                                 kObstacleMarginMm)) {
    return false;
  }
  // 緑エリアの境目。こちらはコースの実寸で見る。方位の丸ごと落としはもう使わない（0.0）。
  return sumofield::maybeBottle(kScanCenterAheadMm, kSonarAheadMm, bearingDeg,
                                scanBinMm[bin] * kRawToFieldMm, 0.0,
                                kScanFreeBearingDeg, kGreenMarginMm, kScanFarLimitMm);
}

// 往復ぶんの記録から、いちばん幅の広い凹みの中心を方位として決める。
// 見つかったら bottleBearingDeg / bottleDistanceMm に入れて true を返す。
bool pickDent(bool filter, double& bearingDeg, double& nearestMm, int& widthDeg) {
  double nearest = -1.0;
  for (int bin = 0; bin < kScanBins; ++bin) {
    if (binIsCandidate(bin, filter) && (nearest < 0.0 || scanBinMm[bin] < nearest)) {
      nearest = scanBinMm[bin];
    }
  }
  if (nearest < 0.0) {
    return false;
  }

  // 「凹みの底にいる」ビンだけを見て、いちばん角度幅の広い連続区間を採る。
  const double limit = nearest + kDentTolMm;
  int bestStart = -1;
  int bestEnd = -1;
  int currentStart = -1;
  int currentEnd = -1;
  for (int bin = 0; bin < kScanBins; ++bin) {
    if (!binIsCandidate(bin, filter) || scanBinMm[bin] > limit) {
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
    return false;
  }

  bearingDeg = (bestStart + bestEnd) / 2.0;
  nearestMm = nearest;
  widthDeg = bestEnd - bestStart;
  return true;
}

// 往復ぶんの記録から、向かう方位を決める。
// 緑エリアに落ちないエコーだけを見る。見つからなければ bottleFound は false のまま
// （以降の区間は skipIf で飛び、7の「未発見」フローでゴールへ向かう）。
// 緑エリアの装飾品へ向かって突っ込むよりは、押し出しを諦めるほうが安全なので、
// フィルタ無しの結果へ落とすことはしない。ただし何が落ちたかはログに出す。
void decideBottleBearing() {
  bottleFound = false;
  bottleBearingDeg = 0.0;
  bottleDistanceMm = -1.0;

  const sumofield::RingView view = sumofield::ringFrom(kScanCenterAheadMm);
  robot().print("  探索: 方位%d度までは障害物の面（%d/cos(θ-%d度)-%d, 余裕%dmm）より手前だけ見る。"
                "土俵は 方位%d度±%d度 距離%dmm（コース実寸より）\n",
                static_cast<int>(kObstacleMaxBearingDeg), static_cast<int>(kObstacleFaceMm),
                static_cast<int>(kObstacleTiltDeg), static_cast<int>(kSonarAheadMm),
                static_cast<int>(kObstacleMarginMm), static_cast<int>(view.centerDeg),
                static_cast<int>(view.halfDeg), static_cast<int>(view.distanceMm));

  int widthDeg = 0;
  if (pickDent(true, bottleBearingDeg, bottleDistanceMm, widthDeg)) {
    bottleFound = true;
    robot().print("  探索: 凹みの中心 %d度 幅 %d度 最短 %dmm（実寸 %dmm）\n",
                  static_cast<int>(bottleBearingDeg), widthDeg,
                  static_cast<int>(bottleDistanceMm),
                  static_cast<int>(bottleDistanceMm * kRawToFieldMm));
    return;
  }

  // ここから下は診断だけ。土俵の外に何が見えていたのかをログへ残す。
  double rawBearing = 0.0;
  double rawNearest = -1.0;
  int rawWidth = 0;
  if (pickDent(false, rawBearing, rawNearest, rawWidth)) {
    robot().print("  探索: 白エリアの中に凹みが無かった（未発見）。緑エリアまで見れば %d度 実寸%dmm\n",
                  static_cast<int>(rawBearing), static_cast<int>(rawNearest * kRawToFieldMm));
  } else {
    robot().print("  探索: 何も見えなかった（未発見）\n");
  }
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
