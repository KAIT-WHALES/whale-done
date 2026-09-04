#pragma once

namespace kait {

// ボトル探索シーンと後続シーンの間で共有する検知結果。
// SumoScenarioが所有し、各シーンへ参照で渡す。
class BottleDetection {
public:
    // 全状態を初期化する（SumoScenario::onEnter が呼ぶ）
    void reset();

    // ボトルを検知できたか（BottleScanCatchScene が設定する）
    void setFound(bool found);

    bool found() const { return found_; }

private:
    bool found_ {false};
};

}  // namespace kait
