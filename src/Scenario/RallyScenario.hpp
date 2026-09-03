#pragma once

#include <vector>

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Scene/RallyGateScene.hpp"

namespace kait {

// ゲート配置のパターン。
// ゲートは大会当日の試走前に公開される（規約6.3.1）ため経路をハードコードできない。
// **スタート前のキャリブレーションで人間がハブのボタンから選ぶ。**
// 当日の配置に合わせて rallyGatesFor() の中身を差し替える。
enum class RallyGatePattern {
    A = 0,
    B,
    C,
};

constexpr int kRallyGatePatternCount = 3;

RallyGatePattern toRallyGatePattern(int index);
int toRallyGatePatternIndex(RallyGatePattern pattern);
const char* rallyGatePatternName(RallyGatePattern pattern);

// パターンに対応するゲート列（赤→青→黄の通過順）を返す。
// ⚠️ いずれも暫定値。試走会・当日の試走で実測して差し替えること。
std::vector<RallyGate> rallyGatesFor(RallyGatePattern pattern);

// ETラリー（規約5.17）シナリオの調整可能パラメータ。
struct RallyScenarioConfig {
    // 赤→青→黄の通過順（規約5.17.3）に並べたゲート列。
    // 空のままなら gatePattern に対応する既定の列を使う。
    std::vector<RallyGate> gates;
    RallyGatePattern gatePattern {RallyGatePattern::A};

    int lapCount {1};              // 何周回ぶん繰り返すか（1周回5点/2周回10点/3周回15点）
    RallyGateSceneConfig gateConfig {};

    // お団子までの行き方。ライントレースで2個目の青まで行き、
    // そこで90度旋回して直進すればお団子の線に出られる。
    int approachBlueCount {2};     // 何個目の青で曲がるか
    int lineTracePower {40};
    int blueConsecutiveCount {3};
    double dangoTurnDeg {90.0};
    int dangoTurnPower {25};
    int findLinePower {30};
    double findLineMaxMm {600.0};  // 直進してもラインが見つからないときの上限

    // 競技開始からこの秒数を過ぎていたらラリーを丸ごと諦めてガレージへ向かう。
    // 動画の「相撲のあと時間があったらラリー、なかったらゴール」に対応する。
    // 0以下なら時間で諦めない（単体で試走するときはこちら）。
    double skipAfterSec {0.0};
};

// ETラリー シナリオ（難所: 規約5.17）。
//
// ET相撲と同じ考え方で攻略する。**お団子（右ラインに並ぶ青・赤・黄・緑のマーカー）
// まで行き、縦方向の軸選定をお団子の色で行い、横方向は自律走行で進む。**
// ゲートが縦向きか横向きかで、そのまま真っすぐ通るか、
// 90度曲がって通ってバックして戻り、また90度曲がるかを切り替える。
//
// 相撲からこのシナリオへは「ライン復帰完了」で移ってくる。
//
// シーン構成:
//   お団子まで: ライントレースで2個目の青 → 90度旋回 → ラインが見つかるまで直進
//   そのあと  : gates × lapCount ぶん RallyGateScene を並べる
class RallyScenario : public IScenario {
public:
    explicit RallyScenario(const RallyScenarioConfig& config = RallyScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    RallyScenarioConfig config_;
    SceneRunner sceneRunner_;
    // 時間切れでラリーを諦めたか（onEnterで決まる）
    bool skipped_ {false};
};

}  // namespace kait
