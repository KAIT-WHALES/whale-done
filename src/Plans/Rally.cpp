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
    /* 1番目 赤(横) */ {2, 5, 3, 5},  // 規約の図5-26の例。当日の値に差し替える
    /* 2番目 青(縦) */ {5, 3, 5, 4},
    /* 3番目 黄(横) */ {1, 2, 2, 2},
};

namespace {

// 通過順（赤→青→黄。kGates の並び順）。ゲートの色名を出す場所（ログ・GateView）で共有する。
constexpr const char* kColorNames[3] = {"赤", "青", "黄"};

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 3周＝9回の通過ぶん、向き直りのデッドレコニング誤差が積算する（doc/rally.md
// 「まだ決まっていないこと」）。周回ごとの基準取り直しなど誤差を抑える対策はまだ入れて
// いないため、まず1周を確実に取ることを優先する（doc自身の優先順位）。誤差対策を
// 入れた、または試走で1周ぶんのズレが小さいと分かったら増やす。
constexpr int kLaps = 1;

// ponytail: 走行体規定書が手元に無いための暫定値（全長＋余裕のつもり）。
// 試走会で走行体の全長を実測し、全長＋数cmの余裕に差し替える。
// 黒線に近い列/行（G1・G5）のゲートでは、この値が帯（kFieldMarginMm）より大きくても
// buildRoute() が格子＋帯の中に収めるので、黒線の向こうを目指すことはない。
constexpr double kRunOutMm = 200.0;

constexpr int kDrivePower = 40;

// 黒線から格子(1列目)までの帯[mm]（コース寸法データで実測。doc/rally.md「座標系と原点」）。
// 1.基準取り直しは黒線の上（コース右端側のライン）で終わるので、格子の交点にぴったり
// 乗っているわけではなく、いちばん近い列（Lコースなら黒線に一番近いG5列）からこの帯ぶん外にある。
constexpr double kBlackLineToGridMm = 180.0;
constexpr double kStartGridX = 5.0 + kBlackLineToGridMm / kGridPitchMm;
// ponytail: シミュレータのキャリブレーション済みコース画像上で「1.基準取り直し」が実際に
// 止まった位置から逆算した値で、実機の値ではない。デリバリーがスタート側を向いて終わるように
// なった（doc/delivery.md 手順7）ので、1.基準取り直しはスタート側の青線（赤エリアの前）で
// 止まるようになり、以前の3.6（デリバリーがガレージ側を向いていたころの値）から変わった。
// デリバリーの終了位置はボトルの色によらず同じなので、この値が色で変わることはない。
// 0.76 から測り直したのは、直進が向き直りの目標角を保つようになったため。それまでは
// 直進の狙いが目標から平均3.9度ずれていて、この値のズレをたまたま打ち消していた。
// いまはズレが0.4度なので、停止位置がそのまま効く（シミュレータの実測はLコース2.04 /
// Rコース2.03。tools/sim/test_sim.py の test_rally_reaches_the_dango がこのズレを見ている）。
// 試走会で実測して差し替える。
constexpr double kStartGridY = 2.03;

// 基準方位を記録するとき走行体が向いている方向。縦の+y（コース図の下＝格子の5行目の側）を
// 向いていれば 0、上を向いていれば 180。デリバリーは青エリアの前の青線をスタート側（上）へ
// 抜けて終わるようになった（doc/delivery.md 手順7）ので 180。
// ponytail: 試走会で実機の向きを見て確かめる。
constexpr double kEntryHeadingOffsetDeg = 180.0;

// ponytail: 120秒の無料時間から相撲・フィニッシュぶんを引いた目測の暫定値。
// 試走会で1周にかかる実測時間を見て差し替える。
constexpr double kRallyDeadlineSec = 90.0;

// ponytail: kDrivePowerでの走行速度の目測。区間の時間切れ保険（untilSec）を
// 距離から見積もるのに使う。300（当初の目測）は実際よりだいぶ速く見積もっていて、
// 長い区間（例: R1_3の入口）で本来の距離に届く前に保険が働いて止まってしまっていた。
// シミュレータで測った速さ（kDrivePower=40で約205mm/秒）をもとに、届く前に止まらない
// よう少し低めに置く。試走会で実測して差し替える。
constexpr double kMmPerSec = 180.0;
constexpr double kInsuranceMarginSec = 1.0;  // 見積り時間に足す余裕

constexpr double kRecoverMaxSec = 10.0;  // 1.基準取り直しの保険
constexpr double kZeroRecordSec = 0.1;   // 2.基準方位を記録するだけの短い区間

// 離脱時に向く方向（Lコース）。ET相撲の右ラインは格子の x 負側（コース図の左、G1 の側）にあり、
// 基準方位(+y＝下向き＝0度)から見ると右手側なので -90度（src/Plans/RallyRoute.hpp の headingTo と
// 同じ規約）。Rコースは鏡像なので、台本の中で符号を反転する。
constexpr double kDepartureHeadingOffsetDeg = -90.0;
constexpr double kDepartureMaxSec = 10.0;  // 4.離脱の保険
constexpr double kHandoverMaxSec = 20.0;   // 5.団子の青へ の保険
// ═════════════════════════════════════════════════════════════════

double gFieldZeroDeg = 0.0;  // 基準方位。ラリー場に入った直後に記録する

double insuranceSec(double mm) {
  return mm / kMmPerSec + kInsuranceMarginSec;
}

}  // namespace

void makeRallyPlan(Plan& plan) {
  auto deadlineOver = [] { return robot().elapsedSec > kRallyDeadlineSec; };

  // 1. 基準取り直し。デリバリーが青エリアの前の青線を抜けた位置・向き（色によらず同じ1点、
  // スタート側を向いてライントレース済み）で終わるようになった（doc/delivery.md 手順7）。
  // ponytail: いまのこの区間は「次に見つけた青線まで進む」ので、スタート側にある別の青線
  // （赤エリアの前）まで進んでしまう。デリバリー側で位置が確定したので、この区間は
  // 要らないか、進まずに姿勢だけ整えるものへ変える余地がある。試走会で確かめる。
  plan.step("1_基準取り直し")
      .lineTrace(kDrivePower)
      .untilColor(Color::Blue)
      .untilSec(kRecoverMaxSec);

  // 2. 基準方位の記録。turnTo は起動時からの絶対角度なので、ここでの向きを
  // 「縦(Y)方向=0度」として、以降の目標角はここからの相対で与える。
  plan.step("2_基準方位記録")
      .onStart([] { gFieldZeroDeg = normalizeDeg(robot().headingDeg + kEntryHeadingOffsetDeg); })
      .stay()
      .untilSec(kZeroRecordSec);

  // 3. 周回。経路は kGates から机上で組み立てるだけで、走行中の経路探索はしない。
  const Point start = gridToMm(kStartGridX, kStartGridY, robot().leftCourse);
  const std::vector<Point> route = buildRoute(kGates, kLaps, start, robot().leftCourse, kRunOutMm);

  Point prev = start;
  for (std::size_t i = 0; i < route.size(); ++i) {
    const int lapNum = static_cast<int>(i / 6) + 1;
    const int gateNum = static_cast<int>((i / 2) % 3) + 1;
    const char* colorName = kColorNames[(i / 2) % 3];
    const char* side = (i % 2 == 0) ? "入口" : "出口";

    const double h = headingTo(prev, route[i]);
    const double d = distanceTo(prev, route[i]);
    prev = route[i];

    char turnName[48];
    std::snprintf(turnName, sizeof(turnName), "R%d_%d_%s_%s_向き", lapNum, gateNum, colorName, side);
    char straightName[48];
    std::snprintf(straightName, sizeof(straightName), "R%d_%d_%s_%s_直進", lapNum, gateNum, colorName,
                  side);

    // 期限を過ぎたらこの2区間ごと飛ばす。残りの周回が飛んで4の離脱へ落ちる。
    plan.step(turnName)
        .skipIf(deadlineOver)
        .turnTo([h] { return normalizeDeg(gFieldZeroDeg + h); });

    // 直進は、直前の向き直りと同じ目標角を渡して走る。向き直りは許容誤差(9度)の
    // 手前で終わるので、そのときの向きをそのまま保つと誤差が固定されてしまう。
    // 目標角を渡せば、走りながらその向きへ寄せていく。
    plan.step(straightName)
        .skipIf(deadlineOver)
        .straightByBoth(kDrivePower, [h] { return normalizeDeg(gFieldZeroDeg + h); })
        .untilMm(d)
        .untilSec(insuranceSec(d));
  }

  // 4. 離脱。ET相撲の右ライン（Lコースならコース図の左）へ向き直り、黒線に復帰する。
  // ここで積もったオドメトリ誤差がリセットされる。期限を過ぎていても必ず走る。
  plan.step("4_離脱_向き直り")
      .turnTo([] { return normalizeDeg(gFieldZeroDeg + robot().courseSign() * kDepartureHeadingOffsetDeg); });

  plan.step("4_離脱_直進")
      .straightByBoth(kDrivePower,
                      [] {
                        return normalizeDeg(gFieldZeroDeg +
                                            robot().courseSign() * kDepartureHeadingOffsetDeg);
                      })
      .untilBlackLine()
      .untilSec(kDepartureMaxSec);

  // 5. 団子の青まで進んで終わる。団子は相撲の右ラインの丸マーカー4つ（上から青・赤・黄・緑）で、
  // 青はその一番上にしかないので、下から来ても緑・黄・赤は通り過ぎる。
  // ここがラリーの終了位置で、ET相撲の開始位置（makeSumoPlan はここから始まる）。
  plan.step("5_団子の青へ")
      .lineTrace(kDrivePower)
      .untilColor(Color::Blue)
      .untilSec(kHandoverMaxSec);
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
