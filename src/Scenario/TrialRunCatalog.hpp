#pragma once

#include "../Control/ScenarioRunner.hpp"
#include "RallyScenario.hpp"

namespace kait {

// 試走会で個別に走らせる単位。
// 難所ごとに1項目ずつ用意し、加えて土台のライントレース調整と、
// 本番同様に通す FullCourse を持つ。
// ハブの左右ボタンで選び、センターボタンで確定する（Orchestrator::prepare）。
// 並び順はコースを回る順序に合わせてある（通し走行の順序と一致）。
enum class TrialRunItem {
    LineTrace = 0,   // 難所ではない: ライントレース（PIDゲイン・基準速度の調整）
    BottleDelivery,  // 難所: ボトルデリバリー（規約5.16）
    Sumo,            // 難所: ET相撲（規約5.15）
    Rally,           // 難所: ETラリー（規約5.17）
    Garage,          // 難所ではない: ガレージ＝フィニッシュ（規約5.14）
    FullCourse,      // 上記を通しで実行する
};

constexpr int kTrialRunItemCount = 6;

// 選択インデックス（0始まり）と TrialRunItem を相互に変換する。
// 範囲外のインデックスは TrialRunItem::LineTrace に丸める。
TrialRunItem toTrialRunItem(int index);
int toTrialRunIndex(TrialRunItem item);

// Bluetooth へ出すときの項目名（日本語）
const char* trialRunItemName(TrialRunItem item);

// 通し走行でラリーを諦める経過時間[秒]。
// 最大計測時間120秒のうち、ここを過ぎていたらラリーを飛ばしてガレージへ向かう。
constexpr double kFullCourseRallySkipSec = 90.0;

// 選んだ項目に対応するシナリオを runner へ登録する。
// FullCourse のときは複数のシナリオを本番の順序で積む。
// gatePattern はキャリブレーションで選んだゲート配置（ETラリーでのみ使う）。
void addTrialRunScenarios(ScenarioRunner& runner, TrialRunItem item,
                          RallyGatePattern gatePattern = RallyGatePattern::A);

}  // namespace kait
