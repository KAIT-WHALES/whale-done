// ETラリーの台本。doc/rally.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <cstdio>

#include "Plans.hpp"
#include "RallyRoute.hpp"

namespace kait {

// 当日公開されたLコースの配置に書き換える。値は GX-Y の X と Y。
// 通過順（赤→青→黄）は規約で固定なので、表の並び順が通過順。色・向きは持たない
// （y1==y2なら横ゲート、x1==x2なら縦ゲートと座標から決まる）。
constexpr Gate kGates[3] = {
    /* 1番目 赤(横) */ {3, 1, 2, 1},
    /* 2番目 青(縦) */ {1, 3, 1, 4},
    /* 3番目 黄(横) */ {3, 5, 4, 5},
};

namespace {

// 通過順（赤→青→黄。kGates の並び順）。ゲートの色名を出す場所（ログ・GateView）で共有する。
constexpr const char* kColorNames[3] = {"赤", "青", "黄"};

// tools/rallyroute の出力をコース左下原点の座標[mm]で貼り付ける（Y上向き）。
// 並んだ点は必ずX・Yのどちらかがそろっている＝斜めの区間は無く、旋回はすべて90度になる
// （doc/rally.md「経路の決め方」。崩れていないかは tools/sim/test_sim.py の
// test_every_leg_runs_along_an_axis が見張る）。
// 開始位置（kStartPointL）は書かず、その次の点から並べる。台本は「前の点→次の点」で
// 向きと距離を出すので、ツール側の開始位置が kStartPointL と違うと1区間目だけ狂う。
// L/Rそれぞれのコース座標をそのまま使う。走行時にXを鏡像化しない。
// ゲート配置を変更したら、ツール（make rally）を再実行して更新する。
constexpr Point kOptimizedRoute[] = {
  {2237.3, 1617.3},
  {1432.1, 1617.3},
  {1432.1, 1244.8},
  {1432.1, 1114.8},
  {907.9, 1114.8},
  {907.9, 849.8},
  {1307.1, 849.8},
  {1662.1, 849.8},
  {1662.1, 744.8},
  {1662.1, 250.0},
  {1432.1, 250.0},
  {1432.1, 1244.8},
  {1432.1, 1617.3},
  {907.9, 1617.3},
  {907.9, 849.8},
  {1307.1, 849.8},
  {1662.1, 849.8},
  {1662.1, 744.8},
  {1662.1, 250.0},
  {1432.1, 250.0},
  {1432.1, 1244.8},
  {1432.1, 1617.3},
  {907.9, 1617.3},
  {907.9, 849.8},
  {1307.1, 849.8},
  {1662.1, 849.8},
  {1662.1, 744.8},
  {1662.1, 250.0},
  {1177.1, 250.0},
  {1177.1, 1309.8},
  {1020.0, 1309.8},
  {1020.0, 1309.8},
};
constexpr std::size_t kOptimizedRouteCount = sizeof(kOptimizedRoute) / sizeof(kOptimizedRoute[0]);

// 上の表には、同じ点の並びがそのまま何回か続くところがある（ツールが周回ぶんを
// 展開して出すため）。そこは1回ぶんだけ区間にして、残りは Plan にくり返してもらう
// （区間の数はそのまま実機のヒープに効く。doc/design/memory.md）。
// くり返す並びは「同じ点に戻ってくる」こと。戻ってこないと、続きの区間が別の場所から引かれる。
// make rally を実行し直したら、この3つも表に合わせて書き換える
// （合っているかは tools/sim/test_sim.py の test_rally_repeat_matches_the_route が見張る）。
// いまの表は3周ぶん（gates.json の laps=3）。1周ぶん9点を kRepeatTimes 回くり返す。
constexpr std::size_t kRepeatFromPoint = 10;   // 何番目の点から（0始まり）
constexpr std::size_t kRepeatPointCount = 9;  // 何点ぶんが
constexpr int kRepeatTimes = 2;               // 合計何回くり返されているか（1ならくり返しなし）

// ★方位の向きの決まりごと（ここを間違えると経路が左右反転する）
// 経路の座標は「上から見た図・Y上向き」で、headingTo() は +X（右）が -90度＝左まわりが正。
// 走行体の robot().headingDeg は左に回すと増える＝反時計回りが正なので、符号が逆になる。
// Rコースでは点を鏡像化してからheadingTo()を計算するため、方位の反転も自動で反映される。

// ラリーの開始位置（＝経路の原点）。デリバリーの終わりは、ラリー場の右ラインにある
// 「青エリアの前の青線」の上（doc/rally.md 手順7・doc/delivery.md）。コース資料の実測値で
// Lコースの (2237.3, 1051.8)mm。tools/rallyroute/gates.json の start と同じ値にすること
// （ずれると、ツールが出す経路の1区間目だけ別の場所から引かれて、走行体がコースの外へ出る）。
constexpr Point kStartPointL = {2237.3, 1051.8};

// 離脱で戻る黒線（ET相撲の右ライン）のx[mm]。コース資料の実測値。Rコースは鏡像なので
// 距離だけ使う（向きは courseSign() が面倒を見る）。
constexpr double kRightLineXMm = 907.9;

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 走る速さ。ラリーは周回ぶんの時間が効くので、直進・ライントレースともここで上げる。
// 上げると1区間あたりの滑りとオーバーランが増える（デッドレコニングの誤差が積もる）ので、
// 試走会で 50〜60 のあいだで詰める。変えたら kMmPerSec も一緒に直すこと。
constexpr int kDrivePower = 55;
constexpr double kMinLegMm = 1.0;  // これより短い区間は作らない（同じ点が続いたとき）
// 区間開始時に予定値と実測値を1行だけ出す。試走会で誤差を見るとき true にする。
// true のあいだは区間ごとに .onStart() が1つ増え、捕獲（点・距離・方位で約40バイト）と
// 走り方が使う onStart との連結ぶんをヒープから取る（src/Plan.hpp の CaptureLimit）。
// false なら .onStart() ごと付かないので、まったく取らない。
constexpr bool kRallyTracePose = false;

// 向き直りの精度。ラリーは方位のズレがそのまま距離の先で効く（1度で1000mm先が17mmずれる）ので、
// turnTo の既定（許容9度・power35）では足りない。許容を詰めて、目標の手前で減速できるよう
// power は kMinTurnPower(35) より大きくする（src/Moves.cpp のコメント参照）。
constexpr int kTurnPower = 50;
constexpr double kTurnToleranceDeg = 2.0;

// Rコースで、周回の目標方位を左右反転するか。ここが今いちばんの未決着（doc/rally.md）。
//   false（いま）… 実機の試走でRコースが正しく走った側。Lコースは実機で未確認。
//   true         … 幾何とシミュレータが正しいとする側（経路の点はLコースの座標なので、
//                  鏡像のRコースでは反転が要る）。true にすると
//                  tools/sim/test_sim.py の test_rally_goes_into_the_grid が L/R とも通る。
// 実機のRが false で正しいなら、同じコードで走るLコースは鏡像に走っているはず。
// 試走会ではまずLコースを1周だけ走らせて、どちらが正しいかを決めること
// （手順は doc/rally.md「Rコースの方位の反転」）。
// 反転が要ると分かったら、「4_離脱_向き直り」の courseSign() 側と食い違わないかも見る。
constexpr bool kMirrorHeadingOnRightCourse = false;

// 基準方位を記録するとき走行体が向いている方向。座標はY上向きなので、コース図の上
// （スタート側＝格子の1行目の側＝+y）を向いていれば 0、下を向いていれば 180。
// デリバリーはライントレースでスタート側を向いて終わるので 0。
// ponytail: シミュレータもスタート側を向いて記録している。試走会で実機の向きを見て確かめる。
constexpr double kEntryHeadingOffsetDeg = 0.0;

// ponytail: 120秒の無料時間から相撲・フィニッシュぶんを引いた目測の暫定値。
// 試走会で1周にかかる実測時間を見て差し替える。
constexpr double kRallyDeadlineSec = 90.0;

// ponytail: kDrivePowerでの走行速度の目測。区間の時間切れ保険（untilSec）を
// 距離から見積もるのに使う。ここを実際より速く見積もると、長い区間で本来の距離に届く前に
// 保険が働いて止まってしまう。シミュレータで測った速さ（kDrivePower=55で約280mm/秒。
// 40のときは約205mm/秒だったので、だいたい power に比例する）をもとに、
// 届く前に止まらないよう低めに置く。kDrivePower を変えたらここも直す。試走会で実測して差し替える。
constexpr double kMmPerSec = 250.0;
constexpr double kInsuranceMarginSec = 1.0;  // 見積り時間に足す余裕

constexpr double kRecoverMaxSec = 10.0;  // 1.基準取り直しの保険
constexpr double kZeroRecordSec = 0.1;   // 2.基準方位を記録するだけの短い区間

// 離脱時に向く方向（Lコース）。ET相撲の右ラインは格子の x 負側（コース図の左、G1 の側）にあり、
// 基準方位(+y＝上向き＝0度)から見ると左手側なので -90度（src/Plans/RallyRoute.hpp の headingTo と
// 同じ規約）。turnTo に渡すときは上の★の決まりごとどおり courseSign() を掛ける。
constexpr double kDepartureHeadingOffsetDeg = -90.0;
constexpr double kDepartureMaxSec = 10.0;  // 4.離脱の保険
// 離脱で走る距離の上限＝経路の終わりから黒線までの距離＋この余裕。
// 上限を付けないと、線を越えてしまったときにコースの端まで走り続ける。
// 周回で積もった位置の誤差（シミュレータで最大200mmほど）を見込んだ余裕にする。
constexpr double kDepartureExtraMm = 300.0;
// 線を越えていたときに下がって探し直す距離の上限。前進ぶんを戻したうえで、
// カラーセンサ（機体中心より70mm前）が線を越えるまで下がれる長さが要る。
constexpr double kDepartureBackExtraMm = 300.0;
// 黒線を見つけたあと、回転中心が線に乗るまで進む距離＝カラーセンサと回転中心の距離。
// ここが足りないと、向き直ったときセンサが線の横の白に居てなぞれない。
constexpr double kRideOnLineMm = 70.0;

// アーム。下げたままだとゲートの脚に当たるので、周回のあいだは上げておく。
// 角度の決まりはデリバリー（src/Plans/BottleCarry.cpp）と同じで、0度が下限
// （電源投入時の位置）、180度が上げきり。
constexpr double kArmRaisedDeg = 180.0;
constexpr double kArmLoweredDeg = 0.0;
constexpr int kArmPower = 80;
constexpr double kArmRaiseTimeoutSec = 8.0;  // 上げの保険（目標角度に届けば早く抜ける）
constexpr double kArmLowerTimeoutSec = 2.0;  // 下げの保険（押し当て検知で早く抜ける）
// ═════════════════════════════════════════════════════════════════

// 区間名の置き場。Step は名前を const char* のまま持つ（src/Plan.hpp）ので、
// 実行中ずっと生きているところに置く必要がある。区間ごとに std::string を持たせると
// そのぶん実機のヒープを食う。周回ぶんを展開するこの台本では数が多いので効く。
char gStepNames[kOptimizedRouteCount * 2][16];

double gFieldZeroDeg = 0.0;  // 基準方位。ラリー場に入った直後に記録する

double insuranceSec(double mm) {
  return mm / kMmPerSec + kInsuranceMarginSec;
}

}  // namespace

void makeRallyPlan(Plan& plan) {
  auto deadlineOver = [] { return robot().elapsedSec > kRallyDeadlineSec; };

  // 1. 基準取り直し。デリバリー終了位置はボトル色で3通りあるため、
  // ponytail: 本来は黒線復帰後 deliveryBlueLineCount() ぶん青線を数えて
  // 色によらない同じ1点まで戻るべき（doc/rally.md）だが、暫定実装として
  // 直近の青線まで進むだけにしている。試走会で誤差を見て、必要なら足す。
//   plan.step("1_基準取り直し")
//       .lineTrace(kDrivePower)
//       .untilColor(Color::Blue)
//       .untilSec(kRecoverMaxSec);

  // 1-b. アームを上げる。下げたままだとゲートの脚に当たるので、周回のあいだは上げたままにする。
  // 上げるとカラーセンサが前を向いて線は見えなくなるが、周回(3)はデッドレコニングだけで
  // 走るので困らない（線を見るのはアームを下げ直したあとの4・5だけ）。
  // 上げる動きで機体が揺れるので、基準方位(2)はアームが上がりきってから記録する。
  plan.step("1-b_アーム上げ")
      .armTo(kArmRaisedDeg, kArmPower)
      .untilArmStall()  // 上げきり（機械的な上限）で止まったら、目標角度に届かなくても次へ
      .untilSec(kArmRaiseTimeoutSec);

  // 2. 基準方位の記録。turnTo は起動時からの絶対角度なので、ここでの向きを
  // 「縦(Y)方向=0度」として、以降の目標角はここからの相対で与える。
  plan.step("2_基準方位記録")
      .onStart([] { gFieldZeroDeg = normalizeDeg(robot().headingDeg + kEntryHeadingOffsetDeg); })
      .stay()
      .untilSec(kZeroRecordSec);

  // 3. 周回。経路は kGates から机上で組み立てるだけで、走行中の経路探索はしない。
  const Point start = kStartPointL;

  Point prev = start;
  std::size_t lapMark = 0;  // くり返しの「ここから」
  for (std::size_t i = 0; i < kOptimizedRouteCount; ++i) {
    if constexpr (kRepeatTimes > 1) {
      if (i == kRepeatFromPoint) {
        lapMark = plan.mark();
      } else if (i == kRepeatFromPoint + kRepeatPointCount) {
        // 1回ぶんを並べ終えた。残りは Plan にくり返してもらい、同じ並びの点は読み飛ばす。
        // 並びは同じ点に戻ってくるので、prev はそのままでよい。
        plan.repeatFrom(lapMark, kRepeatTimes);
        i += kRepeatPointCount * (kRepeatTimes - 1) - 1;  // ループの ++i ぶんを引く
        continue;
      }
    }

    const Point routePoint = kOptimizedRoute[i];
    // 方位は float で持つ。ラムダに double を捕まえると実機の std::function に収まらず、
    // 区間ごとにヒープのかたまりが1つ増える（src/Plan.hpp の CaptureLimit）。
    const float h = static_cast<float>(headingTo(prev, routePoint));
    const double d = distanceTo(prev, routePoint);
    // 同じ点が続くとき（ツールが終点の向きぶんに出す重複など）は区間を作らない。
    // 距離0の区間は headingTo が 0 を返すので、意味の無い向き直りが入ってしまう。
    if (d < kMinLegMm) {
      continue;
    }
    prev = routePoint;

    char* turnName = gStepNames[i * 2];
    std::snprintf(turnName, sizeof(gStepNames[0]), "R%zu_向き", i + 1);

    // 期限を過ぎたらこの2区間ごと飛ばす。残りの周回が飛んで4の離脱へ落ちる。
    Step& turnStep = plan.step(turnName);
    if constexpr (kRallyTracePose) {
      turnStep.onStart([i, routePoint, h, d] {
        robot().print("RALLY pose[%u] target=(%.1f,%.1f) d=%.1f h=%.1f "
                      "travel=%.1f heading=%.1f rotated=%.1f enc=(%d,%d)\n",
                      static_cast<unsigned>(i + 1), routePoint.x, routePoint.y, d, h,
                      robot().travelledMm, robot().headingDeg, robot().rotatedDeg,
                      robot().motor.getLeftEncoder(), robot().motor.getRightEncoder());
      });
    }
    // turnTo は許容誤差（kTurnToleranceDeg）の内側に入った時点で終わるため、そのまま
    // 次の直進が走り出しの向きを保つだけだとズレを引き継ぐ（doc/design/plan-guide.md）。
    // turnTo と直進の両方に同じ目標角を渡し、直進中も寄せ続けることでズレを縮める。
    // 方位の反転は kMirrorHeadingOnRightCourse（上の「実機で合わせる値」の帯）で切り替える。
    // ★の決まりごとと、そこに書いた未決着の経緯を読んでから触ること。
    const float sign = (!robot().leftCourse && kMirrorHeadingOnRightCourse) ? -1.0f : 1.0f;
    auto legTargetDeg = [h, sign] { return normalizeDeg(gFieldZeroDeg + sign * h); };
    turnStep.skipIf(deadlineOver)
        .turnTo(legTargetDeg, kTurnPower, kTurnToleranceDeg);

    char* straightName = gStepNames[i * 2 + 1];
    std::snprintf(straightName, sizeof(gStepNames[0]), "R%zu_直進", i + 1);
    plan.step(straightName)
      .skipIf(deadlineOver)
      .straightByBoth(kDrivePower, legTargetDeg)
      .untilMm(d)
      .untilSec(insuranceSec(d));
  }

  // 3-b. 周回が終わったのでアームを下げる。ここから先（4の黒線復帰・5のライントレース）は
  // カラーセンサで床を見るので、下げて元の向きに戻しておく必要がある。
  // 下限（原点）へ押し当てる形なので、目標角度まで届かないことがある。
  // 押し当たって止まったら（.untilArmStall）、時間切れを待たずに次へ進む。
  plan.step("3-b_アーム下げ")
      .armTo(kArmLoweredDeg, kArmPower)
      .untilArmStall()
      .untilSec(kArmLowerTimeoutSec);

  // 4. 離脱。ET相撲の右ライン（Lコースならコース図の左）へ向き直り、黒線に復帰する。
  // ここで積もったオドメトリ誤差がリセットされる。期限を過ぎていても必ず走る。
  auto departureTargetDeg = [] {
    return normalizeDeg(gFieldZeroDeg + robot().courseSign() * kDepartureHeadingOffsetDeg);
  };
  plan.step("4_離脱_向き直り")
      .turnTo(departureTargetDeg, kTurnPower, kTurnToleranceDeg);

  // 走る距離は経路の終わり（＝ツールの finish）から黒線までの見込み。上限を付けておかないと、
  // 誤差で線を越えていたときにコースの端まで走り続ける。
  const double departureMm =
      (kOptimizedRouteCount > 0 ? kOptimizedRoute[kOptimizedRouteCount - 1].x : kStartPointL.x) -
      kRightLineXMm + kDepartureExtraMm;

  // turnTo は許容誤差の内側に入った時点で終わるため、直進に同じ目標角を渡して
  // 走行中も寄せ続ける（doc/design/plan-guide.md）。離脱は距離が長いので、向きの
  // ズレを持ち越すと横ずれが大きくなる。
  plan.step("4_離脱_直進")
      .straightByBoth(kDrivePower, departureTargetDeg)
      .untilBlackLine()
      .untilMm(departureMm)
      .untilSec(kDepartureMaxSec);

  // 積もった誤差で線を越えていたら、下がって探し直す。線の上ならすぐ終わる（0mmで成立する）。
  plan.step("4_離脱_線を探し直す")
      .straight(-kDrivePower)
      .untilBlackLine()
      .untilMm(departureMm + kDepartureBackExtraMm)
      .untilSec(kDepartureMaxSec);

  // 線の手前でカラーセンサが黒を見つけて止まるので、回転中心はまだ線の手前にある。
  // そのまま向き直るとセンサが線から70mm横へ外れ、白の上でなぞり始めてその場で回り続ける。
  // センサが黒を見た位置まで回転中心を進めてから向き直る（ET相撲の「8_線を越える」と同じ）。
  plan.step("4_離脱_線に乗る")
      .straightByBoth(kDrivePower, departureTargetDeg)
      .untilMm(kRideOnLineMm);

  // 5. 線と平行に向き直って終わる。ラリーの終わりは「4で黒線を見つけたところ」で、
  // 団子の青を色で探しにはいかない（青の検知は団子以外の青線とも紛らわしく、見つからないと
  // その場で回り続けるため）。経路の終点(tools/rallyroute の RALLY_FINISH_MM)を団子の青の
  // すぐ下に置いてあるので、黒線に乗った時点でほぼ相撲の開始位置に居る。
  // 線には直角に乗っているので、ここで線と平行（＝基準方位。団子の青はスタート側にある）を向く。
  // 直角のまま渡すと、相撲の最初のライントレースが線を跨いで白へ出てしまう。
  // 団子はコース資料でL/Rとも同じ高さ（上から青1369.8・赤1119.8・黄869.8・緑619.8）。
  // コースの鏡像は左右だけで上下は変わらないので、青はどちらのコースでもスタート側（+y）にある。
  // ここがラリーの終了位置で、ET相撲の開始位置（makeSumoPlan はここから始まる）。
  plan.step("5_線に沿う")
      .turnTo([] { return normalizeDeg(gFieldZeroDeg); }, kTurnPower, kTurnToleranceDeg);
}

std::vector<RallyGateView> rallyGateViews(bool leftCourse) {
  std::vector<RallyGateView> out;
  for (int i = 0; i < 3; ++i) {
    const Gate& g = kGates[i];
    const Point leg1 = gridToMm(g.x1, g.y1, leftCourse);
    const Point leg2 = gridToMm(g.x2, g.y2, leftCourse);
    out.push_back({leg1.x, leg1.y, leg2.x, leg2.y, i + 1, kColorNames[i]});
  }
  return out;
}

}  // namespace kait
