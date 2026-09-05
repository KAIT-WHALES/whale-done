#pragma once

#include "scenario/SceneStatus.hpp"

struct RobotContext;

namespace kait {

class IScene {
public:
    virtual ~IScene() = default;
    virtual void onEnter(RobotContext& ctx) = 0;
    virtual SceneStatus tick(RobotContext& ctx) = 0;
    virtual void onExit(RobotContext& ctx) = 0;
    virtual void reset() = 0;
};

}  // namespace kait
