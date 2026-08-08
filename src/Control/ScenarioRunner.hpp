#pragma once

#include <memory>
#include <vector>
#include "IScenario.hpp"
#include "../Context.hpp"

namespace kait {

struct ScenarioRunnerPolicy {
    bool continueOnFailed {false};
    bool continueOnSkipped {true};
};

class ScenarioRunner {
public:
    explicit ScenarioRunner(const ScenarioRunnerPolicy& policy = ScenarioRunnerPolicy{});

    void addScenario(std::unique_ptr<IScenario> scenario);
    void start(RobotContext& ctx);
    void tick(RobotContext& ctx);
    bool finished() const;
    void clear();
    void reset(RobotContext& ctx);

private:
    bool shouldAdvance(ScenarioStatus status) const;

    std::vector<std::unique_ptr<IScenario>> scenarios_;
    ScenarioRunnerPolicy policy_;
    int currentIndex_ {-1};
    bool entered_ {false};
};

}  // namespace kait
