// ET相撲の台本。doc/sumo.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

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
// 何往復ぶん見渡すか。往路と復路が同じ目盛りに重なるので、増やすほど1角度あたりの
// サンプルが増えて、薄くしか見えなかった角度が埋まる。そのぶん探索の時間は伸びる
// （片道でおよそ5秒。1往復で10秒、2往復で20秒）。
constexpr int kScanRoundTrips = 2;
// 探索中の距離はTRAW（getRawDistance）で読む。DISTLは弱いエコーを-1に落とすので、
// 曲面で黒ラベルのボトルが見えないことがある。
// TRAW換算のmmは実測とのずれが大きいので、絶対値のしきい値で「近い／遠い」を判定しない。
// ここで使うのは、同じ往復のサンプルどうしの比較（いちばん近い帯はどこか）だけ。
constexpr double kDetectMaxMm = 1000.0;  // これより遠いエコーは土俵の外（壁など）とみなして捨てる

// 3. 土俵（灰色の円）の外のエコーを捨てる
// 緑エリアには装飾品が不定に置かれる（doc/detail/02_競技規約.md 5.2.1）。装飾品を凹みとして
// 拾うと、ボトルのない方向へ向き直って突っ込む。ボトルは必ず土俵の円の中にあるので、
// エコーの点が円（＋余裕）の外なら、探索の記録に入れる前に捨てる。
//
// 旋回の中心は車輪間の中心（車軸）で、ソナーはその真上にある。探索の角度θ・ソナーの距離dの
// エコーは、車軸から見て「向きθ・距離 d + kSonarFromAxleMm」の点にある。
// 円の位置は、コース画像から当てはめた円（中心 (659,1938)mm・半径 184mm）を、
// 探索の原点から見た値で持つ。原点は「青の中心から190mm先にカラーセンサ、その40mm後ろが車軸」
//   （車軸から円の中心まで 307mm、向き 53.8度）
// とした。探索の原点や走行体の寸法が変わったら、Fwd と Side を測り直す。
//
// 探索の角度目盛り（scanBearing）で持つので、L/Rコースどちらでも同じ値が使える
// （フィールドが線対称で、探索のまわる向きも左右で入れ替わるため）。
// 余裕は、探索の原点と走行体の寸法の誤差を見込んだもの。円の遠い縁と緑エリアの隙間が
// 30〜40度で30mmほどしかないので、大きくすると、そこの障害物を通してしまう。
constexpr bool kDropOutsideCourse = true;      // 土俵の外のエコーを捨てる
constexpr double kCircleCenterFwdMm = 181.0;   // 車軸から円の中心まで、走行体の前方向 [mm]
constexpr double kCircleCenterSideMm = 248.0;  // 同じく、探索でまわる側（円のある側）へ [mm]。黒線の中心に車軸がある場合
// 1_移動は、円のある側の縁をなぞる（Lコースは実機で Edge::Right が左縁にあたる。Rコースは
// その反対の縁）ので、車軸は線の中心から線幅の半分ほど円の側へずれる。L・Rで同じ値になる。
constexpr double kLineEdgeOffsetMm = 10.0;     // 線の中心より車軸が円の側へずれている量 [mm]
constexpr double kCircleRadiusMm = 184.0;      // 円の半径（線の中心）[mm]
constexpr double kCircleMarginMm = 20.0;       // 円のこれだけ外までを「土俵の中」とみなす
constexpr double kSonarFromAxleMm = 0.0;       // 車軸からソナーまでの前後の距離 [mm]（真上なら0）

// 3. 測距失敗の固定値だけは、緑エリアとして捨てずにボトル候補として残す
// ソナーは測距に失敗すると、真の距離と無関係に決まった生値を返す
// （doc/team/引き継ぎ_距離の信頼性判定.md §2.3。1563/1564µs と 846/847µs の2つ）。
// 距離としては当てにならないが、**エコーが返ってきたこと自体は「そこに何かある」合図**
// なので、これを緑エリアとして捨ててしまうと、土俵の上のボトルを見落とす。
// 実機のログでは、24〜40度のエコーが全部この1563µs（527mm）で、全部捨てられていた。
// そこでこの値だけは距離のしきい値を素通りさせ（円に掛かる向きかどうかだけ見て）、
// 凹みの材料として残す。
// 距離が当てにならないので、これだけで決まった凹みは方位しか信用できない
// （4の接近はDISTLの実測で止まるので、そちらは影響を受けない）。
// ログでは stuck 列で「その角度の記録が固定値から来たか」が分かる。
constexpr bool kKeepStuckEcho = true;   // 固定値のエコーをボトル候補として残す
constexpr int kStuckRawUs = 1563;       // その固定値[µs]（1564も同じ扱いになる）
constexpr double kStuckTolMm = 1.5;     // 換算mmでこの差までを固定値とみなす

// 3. 探索の記録をログに出す（何が見えて、どれを誤検知として捨てたか）
// 往復が終わったあと、角度ごとに「何回見たか／エコーが返ったか／どの門で捨てたか」を
// CSVで吐く。しきい値を合わせ直すときは、これと実際の置き方を突き合わせる。
// Bluetoothへ数十行出すので、そのぶん（実測で百数十ミリ秒）次の区間が遅れる。
// タイムを詰める本番では false にすること。
constexpr bool kDumpScanLog = true;

// 3. TRAWの換算の検算（実機でだけ使う）
// true にすると、相撲の台本のかわりに距離センサの確認だけを走らせる。走行体は動かさない。
// 平らな壁に正面を向けて置き、物差しで測った距離を控えておく。TRAWの生値[µs]と
// DISTLの値[mm]を続けて読み、生値1µsあたり何mmに当たるかをログ（#cmp）に出す。
// 実測（壁まで300mm）では、生値901µs・DISTL295mm で1µsあたり0.327mm。換算0.3375なら304mm、
// 0.1715なら154mmで、0.3375が合う。換算を疑うときはこれで検算する。
constexpr bool kSonarCheck = false;
constexpr int kSonarCheckSamples = 30;  // TRAW・DISTLそれぞれの読み取り回数（最大64）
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
// kDentTolMm は実機で 30 に広げてある。
constexpr double kDentTolMm = 30.0;  // 最短距離からこの差までを「凹みの底」とみなす
constexpr int kDentGapDeg = 10;      // これ未満の切れ目は同じ凹みとして繋ぐ

// 3. 向き直る角度の補正[度]。プラスで左へ、マイナスで右へ寄せる（headingDeg と同じ向き）。
// ソナーの取付角と走行体の正面のずれを吸収する。いまは補正なし（0）。
// 実機で行き過ぎる向きが見えたら、その分だけここに入れる（以前は -5 にしていた）。
// 機体に固定のずれなので、探索を左右どちらにまわしても、L/Rコースどちらでも同じだけ効く。
// （L/Rで逆にズレるなら原因は取付角ではなく探索方向がらみなので、
//   scanDirSign を掛けて反転させる形に変えること）
constexpr double kBearingOffsetDeg = 0.0;

// 4. ボトルへの接近
constexpr int kApproachPower = 60;
constexpr double kApproachStopMm = 60.0;  // 距離センサでここまで近づいたら止まる（目標50mm+余裕10mm）
constexpr double kApproachMaxMm = 400.0;  // 距離センサが不安定なときの保険

// 6. 押し出し
constexpr int kPushPower = 50;

// 6'. 代替フロー（ソナーでボトルが見つからなかったとき）: 土俵を kSweepLanes 本のレーンで
// 掃いて押し出す。
// レーンは黒線に垂直で、外向き（円のある側へ）→ 戻り → 外向き … と交互に並ぶ。奇数本にして
// 最後を外向きで終える（そのまま左ラインへ向かえる）。走行体の位置は、探索の原点（車軸）から
// 見て、前＝黒線の進行方向、側＝円のある側で表す。
//   レーンの前方向の位置は、kSweepTopLaneMm（前端）から kSweepLaneMm 間隔で後ろへ並べる。
//   前端は、アーム先端（車軸の前 約105mm）が緑エリア（前 389mm）に入らない位置に決めてあるので、
//   レーンを増やしたぶんは後ろへ伸びる。5本なら -89 / 1 / 91 / 181 / 271mm で、いちばん後ろの
//   レーンは探索の原点より後ろにある（そこまでバックしてから掃き始める）。
//   アームの掃く幅（アーム幅70mm + ボトル直径66mm = 136mm）で、円の中のボトル（中心は円の中心
//   ＝前181mmから150mm以内＝前31〜331mm）を覆う。3本（91〜271mm）だと、アーム先端が車軸より
//   前にあるぶん、円の手前側が掃き残しになりうるので、後ろへ2本足して5本にしてある。
//   外向きは、車軸が側 kSweepOutMm まで進む。円の遠い縁は側 425mm なので、
//   車体全体が土俵の外へ出てから旋回する。左の黒線の右縁は側 569mm なので、
//   黒線に入らない範囲で止める。
//   戻りは、外向きの終点から、側 -46mm（右ラインの少し向こう）まで進む。次の外向きのレーンで、
//   円の近い縁のボトルもアーム先端より先に置くため。
constexpr bool kSweepFallback = true;      // 見つからなかったとき代替フローを走る（false なら掃かずに左ラインへ渡るだけ）
constexpr bool kSweepOnly = true;          // ソナー探索を飛ばし、土俵全体を掃引して押し出す
constexpr int kSweepPower = 50;
constexpr int kSweepLanes = 5;             // レーンの本数。最後が外向きで終わるように奇数にする
constexpr double kSweepLaneMm = 90.0;      // レーンの間隔（前端から後ろへ）
constexpr double kSweepTopLaneMm = 271.0;  // 前端のレーンの位置（車軸の前方向[mm]。アーム先端が緑エリアに入らない上限）
constexpr double kSweepOutMm = 530.0;      // 外向きのレーンで、車体全体が土俵外へ出るまで車軸が進む距離
constexpr double kSweepBackMm = 576.0;     // 2本目から先のレーン（戻り・外向きとも）で、車軸が進む距離
constexpr double kSweepToLineMaxMm = 150.0;  // 最後のレーンのあと、左ラインを探して進む距離の上限
// 出力を切ってから止まるまでに転がる距離。直進の距離からこの分を引く。これを見込まないと、
// 前進のたびに転がった分が積み重なって、レーンが前へずれる（20mmで、上のレーンが約70mmずれる）。
// 20はシミュレータの値。実機は、直進のあとの停止位置を測って合わせる。
constexpr double kSweepCoastMm = 20.0;
// 偶数本だと最後のレーンが戻り（黒線のほう）で終わり、そのまま左ラインへ進めない。
static_assert(kSweepLanes % 2 == 1, "kSweepLanes は奇数にすること（最後のレーンを外向きで終える）");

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
double approachStartDeg = 0.0;  // 接近を始めたときの向き（ログ用）
double approachStartMm = 0.0;   // 接近を始めたときの走行距離（ログ用）
double bottleBearingDeg = 0.0;  // 見つけたボトルの方位（基準からの角度。探索方向が正）
double bottleDistanceMm = -1.0; // その凹みの最短距離[mm]（ログ用）
int outsideCount = 0;           // 緑エリアとして捨てたエコーの数（ログ用）
int dentFromDeg = -1;           // 採用した凹みの範囲（ログ用）
int dentToDeg = -1;

// ── 角度ごとの内訳（ログ用）。どの門で捨てたかが分かるように別々に数える ──
uint16_t scanBinSeen[kScanBins];  // その角度を見た回数（エコーの有無によらず）
uint16_t scanBinEcho[kScanBins];  // うちエコーが返った回数
uint16_t scanBinFar[kScanBins];   // うち kDetectMaxMm より遠くて捨てた回数
uint16_t scanBinOut[kScanBins];   // うち緑エリアとして捨てた回数
uint16_t scanBinStuck[kScanBins]; // うち測距失敗の固定値だった回数（例外として残した分）
double scanBinOutMm[kScanBins];   // 緑エリアとして捨てたうちの最短[mm]（-1 は無し）

// 探索を始めてから振った角度[度]。往路も復路も同じ目盛りで見る（0＝基準の向き、180＝真後ろ）。
double scanBearing() {
  return scanDirSign * (robot().rotatedDeg - scanOriginDeg);
}

// 探索の角度でソナーを向けたとき、その線が土俵の円（＋余裕）を横切る区間を、ソナーで測る
// 距離[mm]で返す。円に掛からない向きなら false。
// ソナーの取付角のずれ（kBearingOffsetDeg）は、向き直りと同じ形で角度に足す。
bool circleWindowMm(double bearingDeg, double& nearMm, double& farMm) {
  constexpr double kPi = 3.14159265358979323846;
  const double sideMm = kCircleCenterSideMm - kLineEdgeOffsetMm;
  const double centerMm = std::hypot(kCircleCenterFwdMm, sideMm);
  const double centerDeg = std::atan2(sideMm, kCircleCenterFwdMm) * 180.0 / kPi;
  const double sonarDeg = bearingDeg + scanDirSign * kBearingOffsetDeg;
  const double diffRad = (sonarDeg - centerDeg) * kPi / 180.0;
  const double alongMm = centerMm * std::cos(diffRad);  // その向きの線上で、円の中心にいちばん近い点
  const double acrossMm = centerMm * std::sin(diffRad);  // その点から円の中心までの横の距離
  const double reachMm = kCircleRadiusMm + kCircleMarginMm;
  const double halfChordSq = reachMm * reachMm - acrossMm * acrossMm;
  if (halfChordSq < 0.0) {
    return false;
  }
  const double halfChordMm = std::sqrt(halfChordSq);
  nearMm = alongMm - halfChordMm - kSonarFromAxleMm;
  farMm = alongMm + halfChordMm - kSonarFromAxleMm;
  return true;
}

// 測距に失敗したときソナーが返す固定値か。距離は当てにならないが、
// エコーが返ったこと自体は「そこに何かある」合図なので捨てない。
bool isStuckEcho(double mm) {
  if (!kKeepStuckEcho) {
    return false;
  }
  const double stuckMm = kStuckRawUs * UltrasonicSensor::kSoundMmPerUs;
  return std::abs(mm - stuckMm) <= kStuckTolMm;
}

// このエコーは土俵の円の外（緑エリアの装飾品や壁など）のものか。
// 測距失敗の固定値は距離が当てにならないので、円に掛かる向きかどうかだけで見る。
bool isOutsideCourse(double bearingDeg, double mm, bool stuck) {
  if (!kDropOutsideCourse) {
    return false;
  }
  double nearMm = 0.0;
  double farMm = 0.0;
  if (!circleWindowMm(bearingDeg, nearMm, farMm)) {
    return true;
  }
  return !stuck && (mm < nearMm || mm > farMm);
}

// 毎周期の記録。いま向いている角度のビンに、見えた距離のうち最短のものを残す。
void recordScan() {
  const double bearingDeg = scanBearing();
  const int bin = static_cast<int>(std::lround(bearingDeg));
  const bool inRange = (bin >= 0 && bin < kScanBins);  // 行き過ぎ・戻り過ぎ
  if (inRange) {
    ++scanBinSeen[bin];
  }

  const double mm = robot().sonar.getRawDistance();
  if (mm < 0.0) {
    return;  // エコーなし。そもそも何も見えていない
  }
  if (inRange) {
    ++scanBinEcho[bin];
  }
  if (mm > kDetectMaxMm) {
    if (inRange) {
      ++scanBinFar[bin];
    }
    return;  // 土俵の外
  }
  const bool stuck = isStuckEcho(mm);
  if (stuck && inRange) {
    ++scanBinStuck[bin];
  }
  if (isOutsideCourse(bearingDeg, mm, stuck)) {
    ++outsideCount;  // 緑エリアの装飾品や壁。ボトルと間違えないよう記録に入れない
    if (inRange) {
      ++scanBinOut[bin];
      if (scanBinOutMm[bin] < 0.0 || mm < scanBinOutMm[bin]) {
        scanBinOutMm[bin] = mm;
      }
    }
    return;
  }
  if (!inRange) {
    return;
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
  dentFromDeg = -1;
  dentToDeg = -1;

  double nearest = -1.0;
  for (int bin = 0; bin < kScanBins; ++bin) {
    if (scanBinMm[bin] >= 0.0 && (nearest < 0.0 || scanBinMm[bin] < nearest)) {
      nearest = scanBinMm[bin];
    }
  }
  if (nearest < 0.0) {
    robot().print("  探索: 何も見えなかった（未発見。緑エリアとして捨てた %d 件）\n",
                  outsideCount);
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
  dentFromDeg = bestStart;
  dentToDeg = bestEnd;
  bottleBearingDeg = (bestStart + bestEnd) / 2.0;
  bottleDistanceMm = nearest;
  robot().print("  探索: 凹みの中心 %d度 幅 %d度 最短 %dmm（緑エリアとして捨てた %d 件）\n",
                static_cast<int>(bottleBearingDeg), bestEnd - bestStart,
                static_cast<int>(bottleDistanceMm), outsideCount);
}

// 探索の記録をそのままログへ。角度ごとに「見た回数／エコーが返った回数／
// どの門で捨てたか」を並べる。dent=1 は方位を決めるのに採用した角度。
// keepMm/outMm/thrMm の -1 は「該当なし」。thrMm はその角度で土俵の円として通す遠い側の
// 距離[mm]で、-1 はその向きが円に掛からない（測距失敗の固定値も含め、全部捨てる）か、
// 円の判定を切っていることを表す。
// stuck は測距失敗の固定値だった回数。keepMm がその値なら、方位だけが手がかりの検知。
// エコーが1度も返らなかった角度は行を出さない（振った範囲は末尾の deg= を見る）。
void dumpScanLog() {
  if (!kDumpScanLog) {
    return;
  }
  int echo = 0, far = 0, out = 0, stuck = 0, bins = 0, firstDeg = -1, lastDeg = -1;
  robot().print("#scan deg,seen,echo,far,out,stuck,keepMm,outMm,thrMm,dent\n");
  for (int bin = 0; bin < kScanBins; ++bin) {
    echo += scanBinEcho[bin];
    far += scanBinFar[bin];
    out += scanBinOut[bin];
    stuck += scanBinStuck[bin];
    if (scanBinSeen[bin] > 0) {
      ++bins;
      if (firstDeg < 0) {
        firstDeg = bin;
      }
      lastDeg = bin;
    }
    if (scanBinEcho[bin] == 0) {
      continue;  // その角度では何も見えなかった（行を出さない。範囲は末尾の deg= で分かる）
    }
    const bool dent = bottleFound && bin >= dentFromDeg && bin <= dentToDeg;
    double gateNearMm = 0.0;
    double gateFarMm = -1.0;
    if (!kDropOutsideCourse || !circleWindowMm(bin, gateNearMm, gateFarMm)) {
      gateFarMm = -1.0;
    }
    robot().print("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", bin, scanBinSeen[bin], scanBinEcho[bin],
                  scanBinFar[bin], scanBinOut[bin], scanBinStuck[bin],
                  static_cast<int>(scanBinMm[bin]), static_cast<int>(scanBinOutMm[bin]),
                  static_cast<int>(gateFarMm), dent ? 1 : 0);
  }
  robot().print("#scan done bins=%d deg=%d..%d echo=%d far=%d out=%d stuck=%d keep=%d found=%d\n",
                bins, firstDeg, lastDeg, echo, far, out, stuck, echo - far - out,
                bottleFound ? 1 : 0);
  if (bottleFound) {
    robot().print("#scan dent deg=%d..%d center=%d width=%d mm=%d\n", dentFromDeg, dentToDeg,
                  static_cast<int>(bottleBearingDeg), dentToDeg - dentFromDeg,
                  static_cast<int>(bottleDistanceMm));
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

// ── TRAW換算の検算（kSonarCheck）。DISTLとTRAWを交互に読むとモード切替で50msずつ掛かるので、
//    TRAWをまとめて読んでからDISTLをまとめて読む。 ──
constexpr int kCheckMax = 64;
constexpr int kCheckNeed = kSonarCheckSamples < kCheckMax ? kSonarCheckSamples : kCheckMax;
double checkTrawUs[kCheckMax];
double checkDistlMm[kCheckMax];
int checkTrawCount = 0;
int checkDistlCount = 0;

double medianOf(double* v, int n) {
  std::sort(v, v + n);
  return (n % 2 == 1) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

void sampleTraw() {
  const double mm = robot().sonar.getRawDistance();
  if (mm < 0.0 || checkTrawCount >= kCheckMax) {
    return;
  }
  const double us = mm / UltrasonicSensor::kSoundMmPerUs;
  checkTrawUs[checkTrawCount++] = us;
  robot().print("#cmp traw,%d\n", static_cast<int>(us + 0.5));
}

void sampleDistl() {
  const int32_t mm = robot().sonar.getDistance();
  if (mm < 0 || checkDistlCount >= kCheckMax) {
    return;
  }
  checkDistlMm[checkDistlCount++] = mm;
  robot().print("#cmp distl,%d\n", static_cast<int>(mm));
}

void reportSonarCheck() {
  if (checkTrawCount == 0 || checkDistlCount == 0) {
    robot().print("#cmp 読めなかった traw=%d件 distl=%d件\n", checkTrawCount, checkDistlCount);
    return;
  }
  const double us = medianOf(checkTrawUs, checkTrawCount);
  const double distl = medianOf(checkDistlMm, checkDistlCount);
  robot().print("#cmp result traw中央値=%dus(%d件) distl中央値=%dmm(%d件)\n", static_cast<int>(us),
                checkTrawCount, static_cast<int>(distl), checkDistlCount);
  robot().print("#cmp result 1usあたり %.4fmm（今の換算 %.4f=%dmm / 直す前 0.3375）\n", distl / us,
                UltrasonicSensor::kSoundMmPerUs,
                static_cast<int>(us * UltrasonicSensor::kSoundMmPerUs));
}

void makeSonarCheckPlan(Plan& plan) {
  plan.step("確認1_TRAW")
      .onStart([] {
        checkTrawCount = 0;
        checkDistlCount = 0;
      })
      .stay()
      .watch(sampleTraw)
      .until([] { return checkTrawCount >= kCheckNeed; }, "TRAWを読み終えた")
      .untilSec(20.0);

  plan.step("確認2_DISTL")
      .stay()
      .watch(sampleDistl)
      .until([] { return checkDistlCount >= kCheckNeed; }, "DISTLを読み終えた")
      .untilSec(20.0);

  plan.step("確認3_結果")
      .onStart(reportSonarCheck)
      .stay()
      .untilSec(0.0);

  // app.cppは変えないので、後ろのGoalへ流れて走り出さないよう、ここで止め続ける。
  plan.step("確認4_停止")
      .stay()
      .untilSec(3600.0);
}

}  // namespace

void makeSumoPlan(Plan& plan) {
  if (kSonarCheck) {
    makeSonarCheckPlan(plan);
    return;
  }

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
  //    なぞる縁は、円のある側の縁にそろえる（Lコースは Edge::Right、Rコースはその反対）。
  //    L・Rで同じ縁をなぞると、Rコースでは探索の旋回でセンサが線をまたいで、
  //    黒線検知が早く成立し、180度ぶん振れなくなる。
  const Edge moveEdge = side == -1.0 ? Edge::Right : Edge::Left;
  plan.step("1_移動")
      .onStart([] {
        sumoZeroDeg = robot().headingDeg;
        bottleFound = false;
      })
      .lineTrace(kMovePower, moveEdge)
      .untilMm(kMoveMm);

  // 2. 黒ラインと平行（基準の向き）に向き直る
  plan.step("2_姿勢補正")
      .turnTo([] { return sumoZeroDeg; });

  // 3. 止まらずに旋回し続けながらTRAWで見渡す（sumo-probe-detect と同じ形）。
  //    見つけた瞬間に止まるのではなく、kScanRoundTrips 往復ぶんを全部記録してから方位を決める。
  //    ボトルはビーム幅のぶん「角度方向に幅のある凹み」として現れるので、
  //    最初に当たった角度（＝凹みの手前の端）ではなく、凹みの中心へ向かう。
  //    往路と復路は同じ目盛りへ重ねて記録するので、往路で薄かった角度も復路が埋める。
  //    目盛りを作るのは最初の往路だけ。2往復目以降は同じ目盛りに足していく。
  //    kSweepOnly のときは、ソナーの探索（3の区間すべて）を飛ばして、6'の代替フローへ進む。
  const Until skipScan = [] { return kSweepOnly; };
  for (int lap = 1; lap <= kScanRoundTrips; ++lap) {
    char outName[48];
    std::snprintf(outName, sizeof(outName), "3_探索_%d往復目_往路", lap);
    char backName[48];
    std::snprintf(backName, sizeof(backName), "3_探索_%d往復目_復路", lap);

    plan.step(outName)
        .skipIf(skipScan)
        // 目盛りを作るのは最初の往路だけ（2往復目以降は同じ目盛りへ足していく）
        .onStart([scanPower, lap] {
          if (lap != 1) return;
          for (int bin = 0; bin < kScanBins; ++bin) {
            scanBinMm[bin] = -1.0;
            scanBinOutMm[bin] = -1.0;
            scanBinSeen[bin] = 0;
            scanBinEcho[bin] = 0;
            scanBinFar[bin] = 0;
            scanBinOut[bin] = 0;
            scanBinStuck[bin] = 0;
          }
          scanOriginDeg = robot().rotatedDeg;
          outsideCount = 0;
          scanDirSign = (scanPower < 0) ? 1.0 : -1.0;  // .spin は +で右まわり＝rotatedDegは減る
        })
        .spin(scanPower)
        .watch(recordScan)
        .until(touchedLine, "黒線まで振り切った（折り返す）")
        .untilDeg(kMaxScanDeg);

    plan.step(backName)
        .skipIf(skipScan)
        .spin(-scanPower)
        .watch(recordScan)
        .until(touchedLine,
               lap == kScanRoundTrips ? "黒線まで戻った（探索おわり）" : "黒線まで戻った（次の往復へ）")
        .untilDeg(kMaxScanDeg);
  }

  // 3. 往復ぶんの記録から凹みの中心を決めて、何が見えて何を捨てたかをログに出す。
  //    向き直る前に出すのは、採用した凹み（dent=1）まで含めて1か所で読めるようにするため。
  plan.step("3_探索_判定")
      .skipIf(skipScan)
      .onStart([] {
        decideBottleBearing();
        dumpScanLog();
      })
      .stay()
      .untilSec(0.0);

  // 3. 決めた方位へ向き直る。
  //    見つからなかったときは基準の向きに戻すだけ（4以降は skipIf で飛ぶ）。
  plan.step("3_探索_方位へ向く")
      .skipIf(skipScan)
      .turnTo([] { return sumoZeroDeg + scanDirSign * bottleBearingDeg + kBearingOffsetDeg; });

  // 4. ボトルへまっすぐ近づく。3で凹みの中心を向いているので実測距離（DISTL）で止まれる。
  //    本命は距離センサ、保険が走行距離。
  //    直進は向きを保つ制御がない（左右に同じ出力を出すだけ）ので、機体の癖で流れることがある。
  //    その確認のため、接近の前後の向きと走行距離をログに出す。
  plan.step("4_接近")
      .skipIf(notFound)
      .onStart([] {
        approachStartDeg = robot().headingDeg;
        approachStartMm = robot().travelledMm;
        robot().print("  接近開始: 向き %d度\n", static_cast<int>(std::lround(approachStartDeg)));
      })
      .straight(kApproachPower)
      .untilClose(kApproachStopMm)
      .untilMm(kApproachMaxMm);

  // 5. 押し出す方向（コースの左側＝基準から90度）へ向き直る
  plan.step("5_押出姿勢")
      .skipIf(notFound)
      .onStart([] {
        double driftDeg = robot().headingDeg - approachStartDeg;
        while (driftDeg > 180.0) driftDeg -= 360.0;
        while (driftDeg <= -180.0) driftDeg += 360.0;
        robot().print("  接近終了: 向き %d度（接近中に %+d度 変化）走行 %dmm\n",
                      static_cast<int>(std::lround(robot().headingDeg)),
                      static_cast<int>(std::lround(driftDeg)),
                      static_cast<int>(std::lround(robot().travelledMm - approachStartMm)));
      })
      .turnTo([side] { return sumoZeroDeg + side * 90.0; });

  // 6. 黒ラインに届くまで押し出す
  plan.step("6_押出")
      .skipIf(notFound)
      .straight(kPushPower)
      .untilBlackLine();

  // 6'/7. ボトルが見つからなかったときに走る道は、掃引（6'）と左ラインへ渡るだけ（7）の
  //     二択で、どちらを走るかは切り替え（kSweepFallback / kSweepOnly）でコンパイル時に決まる。
  //     走らないほうは組み立てない。区間の数がそのままヒープに効くため
  //     （実機のヒープは32KBしかない。doc/design/memory.md）。
  if (kSweepFallback || kSweepOnly) {
    // 6'. ソナーを使わず、土俵を kSweepLanes 本のレーンで掃く。外向き（円のある側へ）→ 戻り
    //     → 外向き … と交互に進む。レーンは円の外まで延ばすので、当たったボトルは円の外へ出る。
    //     向きはジャイロで保つ（車輪が先に当たって回されても戻る）。
    //     ぶつかったボトルは、進む向きの側（まだ掃いていない側）へ弾かれやすいので、
    //     レーンは後ろから前へ進む順（-89 → 1 → 91 → 181 → 271mm）に並べる。
    //     前端のレーンは緑エリアの手前に固定なので、レーンを増やしたぶんは後ろへ伸びる。
    //     いちばん後ろのレーンは探索の原点より後ろにあるので、まずそこまでバックしてから掃き始める。
    const Until skipSweep = [] { return !kSweepOnly && bottleFound; };
    const std::function<double()> headForward = [] { return sumoZeroDeg; };
    const std::function<double()> headOut = [side] { return sumoZeroDeg + side * 90.0; };   // 円のある側
    const std::function<double()> headBack = [side] { return sumoZeroDeg - side * 90.0; };  // 黒線のほう
    const double firstLaneMm = kSweepTopLaneMm - (kSweepLanes - 1) * kSweepLaneMm;
    // 最初のレーンが探索の原点より後ろなら、その分だけバックして着く（前ならそのまま進む）。
    const int firstLanePower = firstLaneMm < 0.0 ? -kSweepPower : kSweepPower;
    const double firstLaneRunMm = std::max(0.0, std::abs(firstLaneMm) - kSweepCoastMm);

    plan.step("6_掃引_最初のレーンへ")
        .skipIf(skipSweep)
        .straightByGyro(firstLanePower, headForward)
        .untilMm(firstLaneRunMm);

    for (int lane = 1; lane <= kSweepLanes; ++lane) {
      const bool outward = (lane % 2 == 1);  // 奇数のレーンが外向き（最後のレーンも外向きで終わる）
      const std::function<double()>& headLane = outward ? headOut : headBack;
      char name[48];

      std::snprintf(name, sizeof(name), "6_掃引_%d_向く", lane);
      plan.step(name).skipIf(skipSweep).turnTo(headLane);

      // 1本目は右ラインの上から外へ出るぶん短い。2本目から先は、折り返したぶんだけ長く走る。
      std::snprintf(name, sizeof(name), outward ? "6_掃引_%d_外へ" : "6_掃引_%d_戻る", lane);
      plan.step(name)
          .skipIf(skipSweep)
          .straightByGyro(kSweepPower, headLane)
          .untilMm((lane == 1 ? kSweepOutMm : kSweepBackMm) - kSweepCoastMm);

      if (lane == kSweepLanes) {
        break;  // 最後のレーンのあとは、次のレーンへずらさずに左ラインへ向かう
      }
      std::snprintf(name, sizeof(name), "6_掃引_%dへ_向く", lane + 1);
      plan.step(name).skipIf(skipSweep).turnTo(headForward);
      std::snprintf(name, sizeof(name), "6_掃引_%dへ_ずらす", lane + 1);
      plan.step(name)
          .skipIf(skipSweep)
          .straightByGyro(kSweepPower, headForward)
          .untilMm(kSweepLaneMm - kSweepCoastMm);
    }

    // 最後のレーンで、カラーセンサ（アーム先端）は左ラインの手前にある。そのまま進んで線を見つける。
    plan.step("6_掃引_左ラインへ")
        .skipIf(skipSweep)
        .straight(kCrossFieldPower)
        .untilBlackLine()
        .untilMm(kSweepToLineMaxMm);
  } else {
    // 7. 掃引を切っているときは、押し出しの代わりに左ラインまで渡るだけにする
    //    （ゴールは左ラインの先にあるので、見つからなくてもゴールへは向かう）。
    //    右ラインの上から出るので、離れるまでは黒線を見ない。
    const Until found = [] { return bottleFound; };
    plan.step("7_未発見_左ラインへ向く")
        .skipIf(found)
        .turnTo([side] { return sumoZeroDeg - side * -90.0; });

    plan.step("7_未発見_左ラインへ渡る")
        .skipIf(found)
        .straight(kCrossFieldPower)
        .untilBlackLine(kLeaveRightLineMm)  // 左ラインを検知
        .untilMm(kCrossFieldMaxMm);
  }

  // 8〜9. ライン復帰。ゴールへはLコースなら右エッジ（Rコースは左エッジ）をなぞって下る。
  //    6・6'・7は左ラインの手前側の縁で止まるので、そのまま向き直るとセンサは手前側（左エッジ側）に
  //    落ちる。先に線を越えてから下流へ向き直り、センサを線の向こう側（右エッジ側）に置く。
  //    ここで終わり、makeGoalPlan へ渡す。
  plan.step("8_線を越える")
      .straight(kCrossLinePower)
      .untilMm(kCrossLineMm);

  plan.step("9_下流へ向く")
      .turnTo([] { return sumoZeroDeg + kDownstreamDeg; });
}

}  // namespace kait
