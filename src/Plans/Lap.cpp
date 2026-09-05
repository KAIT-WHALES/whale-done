#include <algorithm>
#include <cmath>

#include "Plans.hpp"

namespace kait {

void makeLapPlan(Plan& plan) {
    const double side = robot().leftCourse ? 1.0 : -1.0;
    plan.step("1_ライントレース")
        .lineTrace(40)
        .untilColor(Color::Blue)  // 本命：青マーカーを見つけたら止まる
        .untilSec(20);          // 保険：見つからなくても20秒で止まる
}

}
