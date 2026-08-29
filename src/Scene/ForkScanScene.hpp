#pragma once

#include "../Control/IScene.hpp"
#include "BottleDetection.hpp"

namespace kait {

// フォーク走査シーン（ET相撲 緩和UC:01: 代替フロー）。
// ボトル探索シーン（2回）が検知を1回もできず BottleDetection::found() が false の場合のみ実行される
// （doc/ET相撲_シーケンス図.md §8 SD-6 参照）。
//
// onEnter で detection_.found() を確認し:
//   - true  : 探索済みとして即座にシーンを終わりさせ、次シーン（=BottleApproach）へ遷移する
//   - false : 走査を実行し、detection_.markHandled() を呼んで
//             後続の BottleApproachScene が自身をスキップするように伝える
//
// 走査本体はスタブ（doc 記載の動きは今後の実装で追加する）。
class ForkScanScene : public IScene {
public:
    ForkScanScene(BottleDetection& detection,
                  const char* label = "ForkScanScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    BottleDetection& detection_;
    const char* label_;
    bool skip_ {false};  // onEnter で決定（true: 走査本体を実行しない）
};

}  // namespace kait