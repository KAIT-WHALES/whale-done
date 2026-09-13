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

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
constexpr int kLaps = 3;

// ponytail: 走行体規定書が手元に無いための暫定値（全長＋余裕のつもり）。
// 試走会で走行体の全長を実測し、全長＋数cmの余裕に差し替える。
constexpr double kRunOutMm = 200.0;

constexpr int kDrivePower = 40;

// ponytail: ラリー場入口の格子座標は目測の暫定値。試走会で実際の入口位置を
// 実測して差し替える。なお黒線から格子(1列目)までは180mmの帯があり、
// 格子の交点にぴったり乗っているわけではない（doc/rally.md「座標系と原点」）。
constexpr double kStartGridX = 5.0;
constexpr double kStartGridY = 5.0;

// ponytail: 黒線復帰時にどちら向きで立つか未確認の暫定値（0=上向き/180=下向き）。
// 試走会で基準方位を記録する直前の robot().headingDeg の実際の向きを見て差し替える。
constexpr double kEntryHeadingOffsetDeg = 0.0;

// ponytail: 120秒の無料時間から相撲・フィニッシュぶんを引いた目測の暫定値。
// 試走会で1周にかかる実測時間を見て差し替える。
constexpr double kRallyDeadlineSec = 90.0;

// ponytail: kDrivePowerでの走行速度の目測。区間の時間切れ保険（untilSec）を
// 距離から見積もるのに使う。試走会で実測して差し替える。
constexpr double kMmPerSec = 300.0;
constexpr double kInsuranceMarginSec = 1.0;  // 見積り時間に足す余裕

constexpr double kRecoverMaxSec = 10.0;  // 1.基準取り直しの保険
constexpr double kZeroRecordSec = 0.1;   // 2.基準方位を記録するだけの短い区間

// 向き直りの保険。turnTo は「目標に着いたら止まる」しか終了条件を持たないので、
// 車輪が引っかかると区間が終わらず、以降の相撲・フィニッシュまで巻き添えになる。
// skipIf は区間の開始時にしか見られない（src/Plan.cpp の tick）ため、期限では抜けられない。
constexpr double kTurnMaxSec = 5.0;

// 離脱時に向く方向。基準方位(+y=0度)に対し、左(x負方向)は+90度
// （src/Plans/RallyRoute.hpp の headingTo と同じ規約）。
// ponytail: ET相撲の右ラインが格子のx負側にある前提の暫定値。格子の向きが
// コースのどちら側から始まるかは未確認なので、試走会で確かめて符号を決める。
constexpr double kDepartureHeadingOffsetDeg = 90.0;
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

  // 1. 基準取り直し。デリバリー終了位置はボトル色で3通りあるため、
  // ponytail: 本来は黒線復帰後 deliveryBlueLineCount() ぶん青線を数えて
  // 色によらない同じ1点まで戻るべき（doc/rally.md）だが、暫定実装として
  // 直近の青線まで進むだけにしている。試走会で誤差を見て、必要なら足す。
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
  static const char* kColorNames[3] = {"赤", "青", "黄"};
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
        .turnTo([h] { return normalizeDeg(gFieldZeroDeg + h); })
        .untilSec(kTurnMaxSec);

    plan.step(straightName)
        .skipIf(deadlineOver)
        .straight(kDrivePower)
        .untilMm(d)
        .untilSec(insuranceSec(d));
  }

  // 4. 離脱。左(ET相撲の右ライン)へ向き直り、黒線に復帰する。
  // ここで積もったオドメトリ誤差がリセットされる。期限を過ぎていても必ず走る。
  plan.step("4_離脱_向き直り")
      .turnTo([] { return normalizeDeg(gFieldZeroDeg + kDepartureHeadingOffsetDeg); })
      .untilSec(kTurnMaxSec);

  plan.step("4_離脱_直進")
      .straight(kDrivePower)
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

}  // namespace kait
