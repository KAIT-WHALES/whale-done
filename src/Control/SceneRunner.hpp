#pragma once

#include <memory>
#include <vector>
#include "IScene.hpp"
#include "../Context.hpp"

namespace kait {

class SceneRunner {
public:
    SceneRunner() = default;

    void addScene(std::unique_ptr<IScene> scene);
    void start(RobotContext& ctx);
    void tick(RobotContext& ctx);
    bool finished() const;

    /// 指定インデックスのシーンへジャンプ（非線形遷移）。
    /// 現在のシーンの onExit は呼ばれない（呼び出し側で制御する想定）。
    /// ジャンプ先のシーンの onEnter は次の tick で自動的に呼ばれる。
    void jumpTo(int index);

    /// 1つ前のシーンに戻る。先頭の場合は何もしない。
    void goBack();

    /// 現在のシーンインデックスを返す。
    int currentIndex() const;

    /// シーンが Failed を返して停止したか。
    /// true のとき finished() も true になり、シナリオは Failed を返すべき。
    bool failed() const { return failed_; }

    void clear();
    void reset(RobotContext& ctx);

private:
    std::vector<std::unique_ptr<IScene>> scenes_;
    int currentIndex_ {-1};
    bool entered_ {false};
    bool failed_ {false};
};

}  // namespace kait
