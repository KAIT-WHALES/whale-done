#include "TrialRunCatalog.hpp"

#include "LineTraceScenario.hpp"
#include "SumoScenario.hpp"
#include "BottleDeliveryScenario.hpp"
#include "RallyScenario.hpp"
#include "GarageScenario.hpp"
#include "LineTraceToEndScenario.hpp"

namespace kait {

TrialRunItem toTrialRunItem(int index) {
    if (index < 0 || index >= kTrialRunItemCount) {
        return TrialRunItem::LineTrace;
    }
    return static_cast<TrialRunItem>(index);
}

int toTrialRunIndex(TrialRunItem item) {
    return static_cast<int>(item);
}

const char* trialRunItemName(TrialRunItem item) {
    switch (item) {
        case TrialRunItem::LineTrace:      return "ライントレース";
        case TrialRunItem::BottleDelivery: return "難所: ボトルデリバリー";
        case TrialRunItem::Sumo:           return "難所: ET相撲";
        case TrialRunItem::Rally:          return "難所: ETラリー";
        case TrialRunItem::Garage:         return "ガレージ(フィニッシュ)";
        case TrialRunItem::FullCourse:     return "通し走行";
        default:                           return "不明";
    }
}

namespace {

// キャリブレーションで選んだゲート配置を反映したラリー設定を作る。
// skipAfterSec は通し走行のときだけ入れる（単体で試走するときは時間で諦めない）。
RallyScenarioConfig makeRallyConfig(RallyGatePattern gatePattern, double skipAfterSec) {
    RallyScenarioConfig config;
    config.gatePattern = gatePattern;
    config.gates = rallyGatesFor(gatePattern);
    config.skipAfterSec = skipAfterSec;
    return config;
}

// 通し走行だけ、お団子の青丸を検知した直後にまっすぐ進んで終える
// （SumoScenarioConfig::stopAtDangoBlue参照）。単体で「3: ET相撲」を
// 試すときは既定の SumoScenarioConfig{} のままなので、本来の
// ボトル探索・キャッチ・押し出しの動きに影響しない。
SumoScenarioConfig makeFullCourseSumoConfig() {
    SumoScenarioConfig config;
    config.stopAtDangoBlue = true;
    return config;
}

}  // namespace

void addTrialRunScenarios(ScenarioRunner& runner, TrialRunItem item,
                          RallyGatePattern gatePattern) {
    switch (item) {
        case TrialRunItem::LineTrace:
            runner.addScenario(std::make_unique<LineTraceScenario>());
            return;

        case TrialRunItem::BottleDelivery:
            runner.addScenario(std::make_unique<BottleDeliveryScenario>());
            return;

        case TrialRunItem::Sumo:
            runner.addScenario(std::make_unique<SumoScenario>());
            return;

        case TrialRunItem::Rally:
            runner.addScenario(std::make_unique<RallyScenario>(
                makeRallyConfig(gatePattern, 0.0)));
            return;

        case TrialRunItem::Garage:
            runner.addScenario(std::make_unique<GarageScenario>());
            return;

        case TrialRunItem::FullCourse:
            // コースを回る順序。ガレージに入るとフィニッシュ成立＝競技終了に
            // なるため、難所を回りきってから最後にガレージへ入る（規約5.14）。
            //
            // スタートからボトルデリバリーのゾーンまではただのライントレースで、
            // ライントレースも競技の一部（採点対象）なので明示的に含める。
            // BottleDeliveryScenario の1シーン目はアーム上げ（Delivery1_ArmRaise）
            // であり青マーカーを見ないため、既定設定（青を見てから黒に戻るまで）
            // で先頭に積んでも二重にマーカーを消費することはない。
            runner.addScenario(std::make_unique<LineTraceScenario>());
            runner.addScenario(std::make_unique<BottleDeliveryScenario>());

            // ⚠️急遽の暫定対応: お団子の青丸を検知したら600mmまっすぐ進んで
            // 走行プログラムを終える（SumoScenarioConfig::stopAtDangoBlue）。
            // 姿勢リセット・ボトル探索・キャッチ・押し出し・ライン復帰、
            // その後のライントレース/ラリー/ガレージは一切行わない。
            // この対応が不要になったら、下のコメントアウトへ戻すこと
            // （さらにETラリーの目処が立ったら、その下のコメントアウトへ）。
            runner.addScenario(std::make_unique<SumoScenario>(makeFullCourseSumoConfig()));
            return;
            // runner.addScenario(std::make_unique<SumoScenario>());
            //
            // ⚠️ 暫定: ETラリーがまだ実装できていないため、相撲のあとは
            // Rally/Garageへ進む代わりに、黒線が無くなるまでライントレースして
            // 走行プログラムを終える（LineTraceToEndScenario参照）。
            // ETラリーの目処が立ったら、この1行を外して下のコメントアウトを
            // 戻すこと。
            // runner.addScenario(std::make_unique<LineTraceToEndScenario>());
            // 時間が残っていなければラリーは自分でSkippedを返してガレージへ譲る
            // runner.addScenario(std::make_unique<RallyScenario>(
            //     makeRallyConfig(gatePattern, kFullCourseRallySkipSec)));
            // runner.addScenario(std::make_unique<GarageScenario>());
    }
}

}  // namespace kait
