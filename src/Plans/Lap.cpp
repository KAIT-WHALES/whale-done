// 周回の台本。黒線をなぞって走り、最終直線の青マーカーで止まる。
//
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 区間距離 [mm]。実走行で境界位置を測定した値。
constexpr double kStraight1DistanceMm = 500.0;
constexpr double kSharpCurve1DistanceMm = 320.0;
constexpr double kStraight2DistanceMm = 460.0;
constexpr double kSharpCurve2DistanceMm = 300.0;
constexpr double kStraight3DistanceMm = 370.0;
constexpr double kSharpCurve3DistanceMm = 320.0;
constexpr double kGentleCurveDistanceMm = 2000.0;
constexpr double kFinalStraightDistanceMm = 1000.0;

// 区間ごとのモータ出力（0〜100）。
// 元の出力50を基準に、直線は速く、緩いカーブは中間、厳しいカーブは遅くする。
constexpr int kStraightPower = 55;
constexpr int kGentleCurvePower = 45;
constexpr int kSharpCurvePower = 35;

// 区間ごとのライントレースPID。
// Kp: 現在のズレ、Ki: ズレの累積、Kd: ズレの変化への補正。
constexpr double kStraightKp = 0.50;
constexpr double kStraightKi = 0.00;
constexpr double kStraightKd = 0.00;
constexpr double kGentleCurveKp = 0.65;
constexpr double kGentleCurveKi = 0.00;
constexpr double kGentleCurveKd = 0.01;
constexpr double kSharpCurveKp = 0.75;
constexpr double kSharpCurveKi = 0.00;
constexpr double kSharpCurveKd = 0.03;

constexpr double kLapMaxSec = 60.0;  // LAP全体の時間切れ保険 [秒]
// ═════════════════════════════════════════════════════════════════

}  // namespace

void makeLapPlan(Plan& plan) {
  // Lコースは左エッジ、Rコースは右エッジを走る。
  // コース選択はCalibration.cppで行う。
  const double side = robot().courseSign();
  const Edge traceEdge = side == -1.0 ? Edge::Left : Edge::Right;

  // どの区間からでもLAP全体の時間切れを監視する。
  const auto lapDeadline = [] {
    return robot().elapsedSec >= kLapMaxSec;
  };

  // keepMoving()により、ライントレース区間同士は停止せず連続走行する。
  plan.step("1_直線_420mm")
      .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
      .untilMm(kStraight1DistanceMm)
      .until(lapDeadline, "LAP時間切れ")
      .keepMoving();

  plan.step("2_厳しいカーブ_160mm")
      .lineTrace(kSharpCurvePower, traceEdge, kSharpCurveKp, kSharpCurveKi, kSharpCurveKd)
      .untilMm(kSharpCurve1DistanceMm)
      .until(lapDeadline, "LAP時間切れ")
      .keepMoving();

  plan.step("3_直線_230mm")
      .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
      .untilMm(kStraight2DistanceMm)
      .until(lapDeadline, "LAP時間切れ")
      .keepMoving();

  plan.step("4_厳しいカーブ_160mm")
      .lineTrace(kSharpCurvePower, traceEdge, kSharpCurveKp, kSharpCurveKi, kSharpCurveKd)
      .untilMm(kSharpCurve2DistanceMm)
      .until(lapDeadline, "LAP時間切れ")
      .keepMoving();

  plan.step("5_直線_185mm")
      .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
      .untilMm(kStraight3DistanceMm)
      .until(lapDeadline, "LAP時間切れ")
      .keepMoving();

  plan.step("6_厳しいカーブ_160mm")
      .lineTrace(kSharpCurvePower, traceEdge, kSharpCurveKp, kSharpCurveKi, kSharpCurveKd)
      .untilMm(kSharpCurve3DistanceMm)
      .until(lapDeadline, "LAP時間切れ")
      .keepMoving();

  plan.step("7_緩いカーブ_1000mm")
      .lineTrace(kGentleCurvePower, traceEdge, kGentleCurveKp, kGentleCurveKi, kGentleCurveKd)
      .untilMm(kGentleCurveDistanceMm)
      .until(lapDeadline, "LAP時間切れ")
      .keepMoving();

  // 最終区間は青検知を優先し、見つからない場合は距離・時間で停止する。
  plan.step("8_直線_500mm")
      .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
      .untilColor(Color::Blue)
      .untilMm(kFinalStraightDistanceMm)
      .until(lapDeadline, "LAP時間切れ");
}

}  // namespace kait
