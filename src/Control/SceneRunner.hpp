#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "IScene.hpp"
#include "../Context.hpp"

namespace kait {

struct SceneRunnerPolicy {
    // シーンがFailedを返したとき、次のシーンへ進むか（falseなら走行を打ち切る）。
    bool continueOnFailed {false};
};

class SceneRunner {
public:
    explicit SceneRunner(const SceneRunnerPolicy& policy = SceneRunnerPolicy{});

    void addScene(std::unique_ptr<IScene> scene);

    /// ラベルと「飛ばす条件」つきでシーンを追加する。
    /// skipWhen が真を返すシーンは onEnter されず、次のシーンへ進む。
    /// 条件はシナリオ側（Script）が持つ。シーン同士がフラグで結合することはない。
    void addScene(std::unique_ptr<IScene> scene, const std::string& label,
                  std::function<bool(RobotContext&)> skipWhen);

    void start(RobotContext& ctx);
    void tick(RobotContext& ctx);
    bool finished() const;

    /// シーンが失敗して走行を打ち切ったか。
    bool aborted() const;

    /// 指定インデックスのシーンへジャンプ（非線形遷移）。
    /// 現在のシーンの onExit は呼ばれない（呼び出し側で制御する想定）。
    /// ジャンプ先のシーンの onEnter は次の tick で自動的に呼ばれる。
    void jumpTo(int index);

    /// 1つ前のシーンに戻る。先頭の場合は何もしない。
    void goBack();

    /// 現在のシーンインデックスを返す。
    int currentIndex() const;

    void clear();
    void reset(RobotContext& ctx);

private:
    struct Entry {
        std::unique_ptr<IScene> scene;
        std::string label;
        std::function<bool(RobotContext&)> skipWhen;
    };

    /// まだ入っていないシーンについて skipWhen を評価し、飛ばせるだけ飛ばす。
    void enterCurrentScene(RobotContext& ctx);

    std::vector<Entry> entries_;
    SceneRunnerPolicy policy_;
    int currentIndex_ {-1};
    bool entered_ {false};
    bool aborted_ {false};
};

}  // namespace kait
