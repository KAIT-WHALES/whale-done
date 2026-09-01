#include "TrialRunCatalog.hpp"

#include "LineTraceScenario.hpp"
#include "SumoScenario.hpp"
#include "BottleDeliveryScenario.hpp"
#include "RallyScenario.hpp"
#include "GarageScenario.hpp"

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
        case TrialRunItem::LineTrace:      return "ライントレース調整";
        case TrialRunItem::BottleDelivery: return "難所: ボトルデリバリー";
        case TrialRunItem::Sumo:           return "難所: ET相撲";
        case TrialRunItem::Rally:          return "難所: ETラリー";
        case TrialRunItem::Garage:         return "ガレージ(フィニッシュ)";
        case TrialRunItem::FullCourse:     return "通し走行";
        default:                           return "不明";
    }
}

void addTrialRunScenarios(ScenarioRunner& runner, TrialRunItem item) {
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
            runner.addScenario(std::make_unique<RallyScenario>());
            return;

        case TrialRunItem::Garage:
            runner.addScenario(std::make_unique<GarageScenario>());
            return;

        case TrialRunItem::FullCourse:
            // コースを回る順序。ガレージに入るとフィニッシュ成立＝競技終了に
            // なるため、難所を回りきってから最後にガレージへ入る（規約5.14）
            runner.addScenario(std::make_unique<LineTraceScenario>());
            runner.addScenario(std::make_unique<BottleDeliveryScenario>());
            runner.addScenario(std::make_unique<SumoScenario>());
            runner.addScenario(std::make_unique<RallyScenario>());
            runner.addScenario(std::make_unique<GarageScenario>());
            return;
    }
}

}  // namespace kait
