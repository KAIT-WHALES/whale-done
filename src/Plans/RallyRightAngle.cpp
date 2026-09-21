// ETラリーの台本（直角だけで走る版）。doc/rally.md の「直角だけで走る版」に対応する。
//
// いまのラリー（src/Plans/Rally.cpp）との違いはここだけ。
//   ・移動は縦か横のどちらかだけ。向き直りは必ず90度で、鋭角な旋回が出てこない
//   ・経路はツール（make rally）に出してもらわず、走る前にこの台本が組み立てる。
//     だから当日書き換えるのは Rally.cpp 先頭のゲート配置の表（kGates）だけでよい
//   ・格子の行と行・列と列のあいだの「レーン」を通るので、ゲートの脚から125mm離れる
// 斜めに走らないぶん距離は伸びるが、目標の向きが4方向しかないので方位のズレが積もりにくい。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭、経路の計算は src/Plans/RightAngleRoute.hpp にある。
#include <cstdio>

#include "Plans.hpp"
#include "RightAngleRoute.hpp"

namespace kait {

namespace {

// 実機で合わせる値は params/RallyRightAngle.yml にある。
// 編集は make params（ブラウザ）か params/RallyRightAngle.yml を直接。
// 下のヘッダは make build が作り直す。
#include "generated/RallyRightAngle.params.hpp"

constexpr double kMinLegMm = 1.0;  // これより短い区間は作らない

// 経路の点の置き場。組み立てのたびに確保するとヒープを食うので、ここに固定で持つ
// （実機のヒープは32KBしかない。doc/design/memory.md）。
constexpr std::size_t kRouteCapacity = rightAngleRouteCapacity(kLaps);
Point gRoute[kRouteCapacity];

// 区間名の置き場。Step は名前を const char* のまま持つ（src/Plan.hpp）ので、
// 実行中ずっと生きているところに置く必要がある。1つの点につき「向き」と「直進」で2区間。
char gStepNames[kRouteCapacity * 2][16];

double gFieldZeroDeg = 0.0;  // 基準方位。ラリー場に入った直後に記録する

double insuranceSec(double mm) {
  return mm / kMmPerSec + kInsuranceMarginSec;
}

// Lコースの座標を、走るコースの座標に直す（yは変わらない。gridToMm と同じ扱い）
Point coursePoint(double leftX, double y, bool leftCourse) {
  return {leftCourse ? leftX : kFieldWidthMm - leftX, y};
}

}  // namespace

void makeRallyRightAnglePlan(Plan& plan) {
  auto deadlineOver = [] { return robot().elapsedSec > kRallyDeadlineSec; };

  // 1. 基準取り直しは Rally.cpp と同じく置いていない（doc/rally.md 手順1）。
  // デリバリーが「青エリアの前の青線」の上・スタート側向きで終わるので、そこを原点にする。

  // 2. 基準方位の記録。turnTo は起動時からの絶対角度なので、ここでの向きを
  // 「縦(Y)方向=0度」として、以降の目標角はここからの相対で与える。
  plan.step("2_基準方位記録")
      .onStart([] { gFieldZeroDeg = normalizeDeg(robot().headingDeg + kEntryHeadingOffsetDeg); })
      .stay()
      .untilSec(kZeroRecordSec);

  // 3. 経路を組み立てる。ゲートの配置は Rally.cpp 先頭の表をそのまま使う。
  // ⚠️ Rコースの扱いが Rally.cpp と違う。こちらは点を鏡像にして幾何どおりに計算する
  // （シミュレータと同じ振る舞い）。Rally.cpp は実機での実測に合わせて鏡像にしていない。
  // どちらが正しいかは未決着なので、試走会で確かめて1か所に決めること（doc/rally.md）。
  const bool leftCourse = robot().leftCourse;
  const Gate* gates = rallyGates();
  const Point start = coursePoint(kStartXMm, kStartYMm, leftCourse);
  const Point finish = coursePoint(kFinishXMm, kFinishYMm, leftCourse);
  const std::size_t count = buildRightAngleRoute(gates, kLaps, start, finish, leftCourse,
                                                 kRunOutMm, kGateLegClearanceMm,
                                                 gRoute, kRouteCapacity);

  // 当日の配置しだいでは、どう通っても他のゲートに引っかかることがある。そのときは
  // doc/rally.md のとおり迂回点を手で足すしかないので、気づけるように出しておく。
  const bool orderOk = rightAnglePassOrderOk(start, gRoute, count, gates, kLaps, leftCourse);
  const int legHits = rightAngleLegHits(start, gRoute, count, gates, leftCourse,
                                        kGateLegClearanceMm);
  if (!orderOk || legHits > 0) {
    robot().print("ラリー(直角): 経路に無理がある（通過順=%s 脚に接近=%d区間）。"
                  "doc/rally.md を見て迂回点を足すこと\n",
                  orderOk ? "OK" : "NG", legHits);
  }

  // 4. 周回。点から点へ「向き直り → 直進」の2区間ずつ。向きは必ず90度ずつ変わる。
  Point prev = start;
  for (std::size_t i = 0; i < count; ++i) {
    const Point routePoint = gRoute[i];
    // 方位は float で持つ。ラムダに double を捕まえると実機の std::function に収まらず、
    // 区間ごとにヒープのかたまりが1つ増える（src/Plan.hpp の CaptureLimit）。
    const float h = static_cast<float>(headingTo(prev, routePoint));
    const double d = distanceTo(prev, routePoint);
    if (d < kMinLegMm) {
      continue;
    }
    prev = routePoint;

    // turnTo は許容誤差（kTurnToleranceDeg）の内側に入った時点で終わるため、そのまま
    // 次の直進が走り出しの向きを保つだけだとズレを引き継ぐ（doc/design/plan-guide.md）。
    // turnTo と直進の両方に同じ目標角を渡し、直進中も寄せ続けることでズレを縮める。
    auto legTargetDeg = [h] { return normalizeDeg(gFieldZeroDeg + h); };

    // 期限を過ぎたらこの2区間ごと飛ばす。残りの周回が飛んで5の離脱へ落ちる。
    char* turnName = gStepNames[i * 2];
    std::snprintf(turnName, sizeof(gStepNames[0]), "R%zu_向き", i + 1);
    plan.step(turnName)
        .skipIf(deadlineOver)
        .turnTo(legTargetDeg, kTurnPower, kTurnToleranceDeg);

    char* straightName = gStepNames[i * 2 + 1];
    std::snprintf(straightName, sizeof(gStepNames[0]), "R%zu_直進", i + 1);
    plan.step(straightName)
        .skipIf(deadlineOver)
        .straightByBoth(kDrivePower, legTargetDeg)
        .untilMm(d)
        .untilSec(insuranceSec(d));
  }

  // 5. 離脱。ET相撲の右ライン（Lコースならコース図の左）へ向き直り、黒線に復帰する。
  // ここで積もったオドメトリ誤差がリセットされる。期限を過ぎていても必ず走る。
  // 経路の最後は離脱の起点（finish）で終わっているので、そこから線へ真横に向かうだけ。
  const Point lineOnRight = coursePoint(kRightLineXMm, finish.y, leftCourse);
  const float departureHeading = static_cast<float>(headingTo(finish, lineOnRight));
  auto departureTargetDeg = [departureHeading] {
    return normalizeDeg(gFieldZeroDeg + departureHeading);
  };
  plan.step("6_離脱_向き直り")
      .turnTo(departureTargetDeg, kTurnPower, kTurnToleranceDeg);

  // 走る距離は離脱の起点から黒線までの見込み。上限を付けておかないと、誤差で線を
  // 越えていたときにコースの端まで走り続ける。
  const double departureMm = distanceTo(finish, lineOnRight) + kDepartureExtraMm;

  plan.step("6_離脱_直進")
      .straightByBoth(kDrivePower, departureTargetDeg)
      .untilBlackLine()
      .untilMm(departureMm)
      .untilSec(kDepartureMaxSec);

  // 積もった誤差で線を越えていたら、下がって探し直す。線の上ならすぐ終わる（0mmで成立する）。
  plan.step("6_離脱_線を探し直す")
      .straight(-kDrivePower)
      .untilBlackLine()
      .untilMm(departureMm + kDepartureBackExtraMm)
      .untilSec(kDepartureMaxSec);

  // 7. 団子の青まで進んで終わる。団子は相撲の右ラインの丸マーカー4つ（上から青・赤・黄・緑）で、
  // 青はその一番上にしかないので、下から来ても緑・黄・赤は通り過ぎる。
  // 線には直角に乗るので、なぞる前に線と平行（＝基準方位。団子の青はスタート側にある）を向く。
  // 直角のままなぞり始めると線を跨いで白へ出てしまい、その場で回り続ける。
  // ここがラリーの終了位置で、ET相撲の開始位置（makeSumoPlan はここから始まる）。
  plan.step("7_線に沿う")
      .turnTo([] { return normalizeDeg(gFieldZeroDeg); }, kTurnPower, kTurnToleranceDeg);

  // なぞる縁はコースで変える。線に乗った時点でカラーセンサは線の右（Rコースは左）に居るので、
  // 線へ寄る向きへ曲がる縁を選ぶ（Lコースは右エッジ。Goal.cpp とは逆なので注意）。
  plan.step("7_団子の青へ")
      .lineTrace(kDrivePower, robot().courseSign() == 1.0 ? Edge::Left : Edge::Right)
      .untilColor(Color::Blue)
      .untilSec(kHandoverMaxSec);
}

}  // namespace kait
