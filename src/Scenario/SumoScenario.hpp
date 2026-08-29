#pragma once

#include "../Control/IScenario.hpp"
#include "../Control/SceneRunner.hpp"
#include "../Calculation/BottleSampler.hpp"
#include "../Calculation/utility.hpp"

namespace kait {

// ET相撲シナリオの調整可能パラメータ（doc/sumo.mdの手順1〜6に対応）
struct SumoScenarioConfig {
    // 手順1：移動（ライントレース）
    double lineTraceDistanceMm {100.0};
    int lineTracePower {40};

    // 手順2：姿勢補正
    double headingToleranceRad {0.15};  // 手順2/4前半/5で共通の角度整合の許容誤差（約9度）
    int postureTurnPower {25};

    // 手順3：ボトル探索
    double scanMaxAngleDeg {180.0};
    double scanStepAngleDeg {30.0};
    double scanPauseSec {0.3};
    int scanTurnPower {25};
    int32_t bottleDetectionThresholdMm {200};
    double lineIgnoreMarginRad {utility::degToRad(10.0)};  // 最大旋回角付近で黒線検知を無視する余裕角度
    double minArmRotationRad {utility::degToRad(20.0)};    // 開始ラインの誤検知を無視する最低旋回量
    int requiredHits {2};  // 1回の停止区間で「発見」とみなす最低ヒット数（多数決）

    // 手順4前半：ボトルへの向き直り
    int turnToBottlePower {25};

    // 手順4後半：直線アプローチ
    int approachPower {35};
    int32_t approachStopDistanceMm {80};    // ソナー実測でここまで近づいたら停止
    double approachMaxDistanceMm {400.0};   // ソナーが不安定な場合の保険（積算走行距離）

    // 手順5：押し出し姿勢への旋回
    int pushAlignTurnPower {25};

    // 手順6：押し出し
    int pushPower {40};
};

// ET相撲シナリオ：doc/sumo.mdの動作シーケンス（手順1〜6）を、
// 区間（Step）で構成したシーンの列として構築する。
//
// シーン構成:
//   手順1     LineTraceScene   : ライントレースで指定距離だけ移動する
//   手順2     PostureAlignScene: heading=0へ姿勢補正する
//   手順3     BottleSearchScene: 左（Rコースは右）へその場旋回しながら探索する
//   代替フロー ForkScanScene    : 手順3で未発見だったときだけ実行する（スタブ）
//   手順4前半 TurnToBottleScene: 発見した方向へ向き直る
//   手順4後半 BottleApproachScene: ボトルへ直線的に接近する
//   手順5     PushAlignScene   : 押し出し方向（コース左側）へ向き直る
//   手順6     PushScene        : 黒線に到達するまで押し出す
//
// 「手順3で発見済みならForkScanScene（代替フロー）を飛ばす」という分岐だけが
// ET相撲固有の攻略知識であり、これはScenario自身が持つ
// （シーンをフラグの暗黙結合で自己スキップさせる設計は、シーン列を見ても
//   実際に走る経路が読めなくなるため不採用にした）。
class SumoScenario : public IScenario {
public:
    explicit SumoScenario(const SumoScenarioConfig& config = SumoScenarioConfig{});

    void onEnter(RobotContext& ctx) override;
    ScenarioStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    // シーン列のインデックス（onEnterでのaddScene順と対応させる）
    enum SceneIndex {
        kLineTrace = 0,
        kPostureAlign = 1,
        kBottleSearch = 2,
        kForkScan = 3,
        kTurnToBottle = 4,
        kBottleApproach = 5,
        kPushAlign = 6,
        kPush = 7,
    };

    SumoScenarioConfig config_;
    SceneRunner sceneRunner_;
    BottleSampler bottleSampler_ {config_.bottleDetectionThresholdMm};
};

}  // namespace kait
