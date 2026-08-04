#pragma once

#include "scenario/PhaseStatus.hpp"

struct RobotContext;

namespace kait {

class IPhase {
public:
    virtual ~IPhase() = default;
    virtual void onEnter(RobotContext& ctx) = 0;
    virtual PhaseStatus tick(RobotContext& ctx) = 0;
    virtual void onExit(RobotContext& ctx) = 0;
    virtual void reset() = 0;
};

}  // namespace kait
