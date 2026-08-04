#pragma once

#include <memory>
#include <vector>
#include "scenario/IPhase.hpp"

struct RobotContext;

namespace kait {

class PhaseRunner {
public:
    PhaseRunner() = default;

    void addPhase(std::unique_ptr<IPhase> phase);
    void start(RobotContext& ctx);
    void tick(RobotContext& ctx);
    bool finished() const;

    /// 指定インデックスのフェーズへジャンプ（非線形遷移）。
    /// 現在のフェーズの onExit は呼ばれない（呼び出し側で制御する想定）。
    /// ジャンプ先のフェーズの onEnter は次の tick で自動的に呼ばれる。
    void jumpTo(int index);

    /// 1つ前のフェーズに戻る。先頭の場合は何もしない。
    void goBack();

    /// 現在のフェーズインデックスを返す。
    int currentIndex() const;

    void clear();
    void reset(RobotContext& ctx);

private:
    std::vector<std::unique_ptr<IPhase>> phases_;
    int currentIndex_ {-1};
    bool entered_ {false};
};

}  // namespace kait
