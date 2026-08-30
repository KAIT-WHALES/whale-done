#pragma once

#include "ScriptScenario.hpp"
#include "../Calculation/BottleSampler.hpp"

namespace kait {

// ET相撲シナリオ。doc/sumo.md の動作シーケンス（手順1〜7）を、
// シーンの並びとして compose() に1行ずつ書いている。
//
// 走る順番・分岐・調整値はすべて SumoScenario.cpp の compose() を読めば分かる。
// 新しい書き方のカタログは src/Scene/Script.hpp の先頭にある。
class SumoScenario : public ScriptScenario {
public:
    SumoScenario();

protected:
    void compose(Script& script, RobotContext& ctx) override;

private:
    // 距離センサに唯一アクセスする計測役。探索シーンが値を貯め、
    // その後の「向き直り」「接近」シーンが結果を読む。
    BottleSampler bottleSampler_;
};

}  // namespace kait
