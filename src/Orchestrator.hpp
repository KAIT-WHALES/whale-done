#pragma once

#ifdef alignof
#undef alignof
#endif

#include "Control/ScenarioRunner.hpp"
#include "Scenario/TrialRunCatalog.hpp"

namespace kait {

class Orchestrator {
public:
  Orchestrator();

  void prepare(RobotContext& context);
  void setUpScenario(RobotContext& context);
  void update(RobotContext& context);
  bool isFinished();

  // 実験用: 通常のprepare()の代わりに使う。Bluetooth・コース選択・
  // 黒白輝度測定までは同じだが、青マーカーの静止キャリブレーションと
  // 項目選択の代わりに runBlueEdgeCalibration() を呼ぶ。
  // （src/Experiment/BlueEdgeCalibration.hpp 参照。app.cpp から使う想定）
  void prepareBlueEdgeExperiment(RobotContext& context);

private:
  ScenarioRunner scenarioRunner_;
  // 試走会で走らせる項目（難所ごとのシナリオ）。prepare()で選択する。
  TrialRunItem trialRunItem_ {TrialRunItem::LineTrace};
  // ETラリーのゲート配置。当日の試走前に公開されるため prepare() で人間が選ぶ。
  RallyGatePattern rallyGatePattern_ {RallyGatePattern::A};
  void calibrateBluetooth(RobotContext& context);
  void calibrateCourse(RobotContext& context);
  void selectTrialRunItem(RobotContext& context);
  void selectRallyGatePattern(RobotContext& context);
  void calibrateBlackBrightness(RobotContext& context);
  void calibrateWhiteBrightness(RobotContext& context);
  void calibrateBlueMarker(RobotContext& context);
};

}
