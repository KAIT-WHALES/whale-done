#pragma once

#include <memory>
#include <vector>
#include "scenario/IScene.hpp"

struct RobotContext;

namespace kait {

struct ScenarioRunnerPolicy {
    bool continueOnFailed {false};
    bool continueOnSkipped {true};
};

class ScenarioRunner {
public:
    explicit ScenarioRunner(const ScenarioRunnerPolicy& policy = ScenarioRunnerPolicy{});

    void addScene(std::unique_ptr<IScene> scene);
    void start(RobotContext& ctx);
    void tick(RobotContext& ctx);
    bool finished() const;
    void clear();
    void reset(RobotContext& ctx);

private:
    bool shouldAdvance(SceneStatus status) const;

    std::vector<std::unique_ptr<IScene>> scenes_;
    ScenarioRunnerPolicy policy_;
    int currentIndex_ {-1};
    bool entered_ {false};
};

}  // namespace kait
