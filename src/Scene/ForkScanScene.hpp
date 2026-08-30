#pragma once

#include "../Control/IScene.hpp"

namespace kait {

// フォーク走査シーン（ET相撲 緩和UC:01: 代替フロー）。
// doc/sumo.md の「ボトルが見つからない場合の代替フロー」に対応する。
//
// 実行するかどうか（=手順3の探索で見つけられたか）は、このシーン自身は判断しない。
// SumoScenario がBottleSampler::found()を見て、未発見のときだけ
// SceneRunner::jumpTo() でこのシーンへ遷移させる（見つかっていればこのシーンには
// 一切入らない）。分岐はET相撲固有の攻略知識としてScenario側に置く設計のため
// （2026-08-24 のシーン自己スキップ設計は、フラグの暗黙結合で経路が読めなくなる
// 問題があったため不採用とした）。
//
// 走査本体はスタブ（doc記載の動きは今後の実装で追加する）。
class ForkScanScene : public IScene {
public:
    explicit ForkScanScene(const char* label = "Sumo3b_ForkScan");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;
    void setLabel(const char* label) override { label_ = label; }

private:
    const char* label_;
};

}  // namespace kait
