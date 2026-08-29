#pragma once
#include "../Context.hpp"

namespace kait {

class IDriving {
public:
    virtual ~IDriving() = default;
    virtual void inspection(RobotContext& ctx) = 0;
    virtual void run(RobotContext& ctx) = 0;
};


} // namespace kait
