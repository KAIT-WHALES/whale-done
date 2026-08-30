#pragma once

#include "SceneStatus.hpp"
#include "../Context.hpp"

namespace kait {

class IScene {
public:
    virtual ~IScene() = default;
    virtual void onEnter(RobotContext& ctx) = 0;
    virtual SceneStatus tick(RobotContext& ctx) = 0;
    virtual void onExit(RobotContext& ctx) = 0;
    virtual void reset() = 0;

    // 実機ログとデバッグ表示に使う名前を差し替える。
    // シナリオの台本(Script)に書いた名前をそのままログに出すために使う
    // （シーンクラス側の既定名と台本の名前が食い違うと経路が追いにくくなる）。
    // 引数の文字列はシーンより長生きするものを渡すこと。
    virtual void setLabel(const char* label) { (void)label; }
};

}  // namespace kait
