#pragma once

namespace kait {

// 走る前の準備。Bluetoothをつなぎ、コースを選び、項目ごとに固定値か測定値を選ぶ。
// 各項目では左ボタン=測定、右ボタン=固定値、中央ボタン=決定。
// 測った結果は robot() の targetBrightness / leftCourse / blueWindow に入る。
void calibrate();

}  // namespace kait
