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

// 実機で合わせる値は params/Rally.yml にある。
// 編集は make params（ブラウザ）か params/Rally.yml を直接。下のヘッダは make build が作り直す。
#include "generated/Rally.params.hpp"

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
