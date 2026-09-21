// 周回の台本。黒線をなぞって走り、最終直線の青マーカーで止まる。
//
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

namespace {

// 実機で合わせる値は params/Lap.yml にある。
// 編集は make params（ブラウザ）か params/Lap.yml を直接。下のヘッダは make build が作り直す。
#include "generated/Lap.params.hpp"

}  // namespace

void makeLapPlan(Plan& plan) {
  // Lコースは左エッジ、Rコースは右エッジを走る。
  // コース選択はCalibration.cppで行う。
  // 実機の操舵符号に合わせ、左縁を走るには Right を要求する。
  // Moves.cpp の符号を直すまでの暫定対応。直す日にはこの1行を元に戻すこと。
  const double side = robot().courseSign();
  const Edge traceEdge = side == -1.0 ? Edge::Right : Edge::Left;

  // どの区間からでもLAP全体の時間切れを監視する。
  const auto lapDeadline = [] {
    return robot().elapsedSec >= kLapMaxSec;
  };

  // 調整モードの見方。app.cppは変えず、この台本だけで切り替える。
  //   mode=0 本番: 8区間を連続走行（従来通り）
  //   mode=1 B   : 先頭N区間を1区間ごとに3秒停止（距離と軽いPID確認）
  //   mode=2 A   : 先頭N区間を連続走行しN終了で停止（進入速度が本番と同じ仕上げ）
  const bool tuneB = (kLapTuneMode == 1);
  const bool tuneA = (kLapTuneMode == 2);
  const bool tuning = tuneB || tuneA;
  int tuneN = kLapTuneSteps;
  if (tuneN < 1) tuneN = 1;
  if (tuneN > 8) tuneN = 8;
  // Bは待ち時間ぶんelapsedSecが増えるので時間切れ監視を外す。Aと本番は残す。
  const bool watchDeadline = !tuneB;
  // keepMoving()は「本番は最終以外」「AはN番目以外」「Bはなし」。
  const auto keepUnlessLast = [&](Step& s, int index, int last) {
    if ((!tuning && index < last) || (tuneA && index < tuneN)) {
      s.keepMoving();
    }
  };

  if (!tuning || tuneN >= 1) {
    // keepMoving()により、ライントレース区間同士は停止せず連続走行する。
    Step& s =
        plan.step("1_直線_420mm")
            .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd1Mm);
            })
            .until([] { return robot().travelledMm >= kLapEnd1Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    keepUnlessLast(s, 1, 8);
    if (tuneB) {
      plan.step("1_区切り")
          .stay()
          .onStart([] {
            robot().print("== 1 終了、3秒停止 ==\n");
            robot().display.showNumber(1);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (!tuning || tuneN >= 2) {
    Step& s =
        plan.step("2_厳しいカーブ_160mm")
            .lineTrace(kSharpCurvePower, traceEdge, kSharpCurveKp, kSharpCurveKi, kSharpCurveKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd2Mm - kLapEnd1Mm);
            })
            .until([] { return robot().travelledMm >= kLapEnd2Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    keepUnlessLast(s, 2, 8);
    if (tuneB) {
      plan.step("2_区切り")
          .stay()
          .onStart([] {
            robot().print("== 2 終了、3秒停止 ==\n");
            robot().display.showNumber(2);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (!tuning || tuneN >= 3) {
    Step& s =
        plan.step("3_直線_230mm")
            .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd3Mm - kLapEnd2Mm);
            })
            .until([] { return robot().travelledMm >= kLapEnd3Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    keepUnlessLast(s, 3, 8);
    if (tuneB) {
      plan.step("3_区切り")
          .stay()
          .onStart([] {
            robot().print("== 3 終了、3秒停止 ==\n");
            robot().display.showNumber(3);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (!tuning || tuneN >= 4) {
    Step& s =
        plan.step("4_厳しいカーブ_160mm")
            .lineTrace(kSharpCurvePower, traceEdge, kSharpCurveKp, kSharpCurveKi, kSharpCurveKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd4Mm - kLapEnd3Mm);
            })
            .until([] { return robot().travelledMm >= kLapEnd4Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    keepUnlessLast(s, 4, 8);
    if (tuneB) {
      plan.step("4_区切り")
          .stay()
          .onStart([] {
            robot().print("== 4 終了、3秒停止 ==\n");
            robot().display.showNumber(4);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (!tuning || tuneN >= 5) {
    Step& s =
        plan.step("5_直線_185mm")
            .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd5Mm - kLapEnd4Mm);
            })
            .until([] { return robot().travelledMm >= kLapEnd5Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    keepUnlessLast(s, 5, 8);
    if (tuneB) {
      plan.step("5_区切り")
          .stay()
          .onStart([] {
            robot().print("== 5 終了、3秒停止 ==\n");
            robot().display.showNumber(5);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (!tuning || tuneN >= 6) {
    Step& s =
        plan.step("6_厳しいカーブ_160mm")
            .lineTrace(kSharpCurvePower, traceEdge, kSharpCurveKp, kSharpCurveKi, kSharpCurveKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd6Mm - kLapEnd5Mm);
            })
            .until([] { return robot().travelledMm >= kLapEnd6Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    keepUnlessLast(s, 6, 8);
    if (tuneB) {
      plan.step("6_区切り")
          .stay()
          .onStart([] {
            robot().print("== 6 終了、3秒停止 ==\n");
            robot().display.showNumber(6);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (!tuning || tuneN >= 7) {
    Step& s =
        plan.step("7_緩いカーブ_1000mm")
            .lineTrace(kGentleCurvePower, traceEdge, kGentleCurveKp, kGentleCurveKi, kGentleCurveKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd7Mm - kLapEnd6Mm);
            })
            .until([] { return robot().travelledMm >= kLapEnd7Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    keepUnlessLast(s, 7, 8);
    if (tuneB) {
      plan.step("7_区切り")
          .stay()
          .onStart([] {
            robot().print("== 7 終了、3秒停止 ==\n");
            robot().display.showNumber(7);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (!tuning || tuneN >= 8) {
    // 最終区間は青検知を優先し、見つからない場合は距離・時間で停止する。
    Step& s =
        plan.step("8_直線_500mm")
            .lineTrace(kStraightPower, traceEdge, kStraightKp, kStraightKi, kStraightKd)
            .onStart([] {
              robot().print("  区間長: %.0fmm\n", kLapEnd8Mm - kLapEnd7Mm);
            })
            .untilColor(Color::Blue)
            .until([] { return robot().travelledMm >= kLapEnd8Mm; }, "終了位置に到達");
    if (watchDeadline) s.until(lapDeadline, "LAP時間切れ");
    if (tuneB) {
      plan.step("8_区切り")
          .stay()
          .onStart([] {
            robot().print("== 8 終了、3秒停止 ==\n");
            robot().display.showNumber(8);
          })
          .untilSec(kLapTunePauseSec);
    }
  }

  if (tuning) {
    // app.cppは変えないため、調整時はここで止めて後続難所へ流れないようにする。
    plan.step("調整終了_停止継続")
        .stay()
        .onStart([] {
          robot().print("== 調整停止 ==\n");
          robot().display.showChar('E');
        })
        .untilSec(3600.0);
  }
}

}  // namespace kait
