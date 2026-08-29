#pragma once

#include "ScenarioStatus.hpp"
#include "../Context.hpp"

namespace kait {

class IScenario {
public:
    virtual ~IScenario() = default;
    virtual void onEnter(RobotContext& ctx) = 0;
    virtual ScenarioStatus tick(RobotContext& ctx) = 0;
    virtual void onExit(RobotContext& ctx) = 0;
    virtual void reset() = 0;
};

}  // namespace kait
