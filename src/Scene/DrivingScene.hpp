#pragma once

#include <memory>
#include "../Control/IScene.hpp"
#include "../Driving/IDriving.hpp"
#include "../Judgement/IJudgement.hpp"

namespace kait {

// 汎用走行シーン：走行クラスと判定クラスを組み合わせて使う。
// 判定クラスがtrueを返すまで走行クラスのrun()を呼び続ける。
class DrivingScene : public IScene {
public:
    DrivingScene(std::unique_ptr<IDriving> driving,
                 std::unique_ptr<IJudgement> judgement,
                 const char* label = "DrivingScene");
    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    std::unique_ptr<IDriving> driving_;
    std::unique_ptr<IJudgement> judgement_;
    const char* label_;
};

}  // namespace kait
