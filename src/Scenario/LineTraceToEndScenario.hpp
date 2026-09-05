#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"

namespace kait {

struct LineTraceToEndScenarioConfig {
    int baseSpeed {40};
    double kp {0.7};
    double ki {0.0};
    double kd {0.0};
    // 白輝度が続いたら見失ったとみなすまでのtick数（8ms×25＝0.2秒）
    int lineLostConsecutiveCount {25};
    double stopSec {0.5};
};

// ⚠️ 暫定シナリオ。ETラリーがまだ実装できていないため、通し走行では
// ET相撲のあとRallyScenario/GarageScenarioへ進む代わりに、これを使う。
//
// やることはライントレースを続けるだけ。黒線が完全に無くなった
// （コースの終端に出た）ところで停止し、走行プログラムを終える。
//
// ETラリーの目処が立ったら、TrialRunCatalog::addTrialRunScenarios の
// FullCourse からこのシナリオを外し、コメントアウトしてある
// RallyScenario/GarageScenario に戻すこと。
class LineTraceToEndScenario : public IScenario {
public:
    explicit LineTraceToEndScenario(
        const LineTraceToEndScenarioConfig& config = LineTraceToEndScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    LineTraceToEndScenarioConfig config_;
    SceneRunner sceneRunner_;
};

}  // namespace kait
