#include "DeliveryPlan.hpp"

namespace kait {

void DeliveryPlan::reset() {
    identified_ = false;
    color_ = CourseColor::Unknown;
}

void DeliveryPlan::setColor(CourseColor color) {
    color_ = color;
    // 赤・青・黄のいずれかに確定したときだけ「判別できた」とみなす。
    // キャリーボトルのラベルはこの3色しかない（規約5.16.1）。
    identified_ = (color == CourseColor::Red ||
                   color == CourseColor::Blue ||
                   color == CourseColor::Yellow);
}

}  // namespace kait
