// 色の判定（HSVのしきい値）のテスト。実機もSPIKE-RTも要らない。
//
//   make test
//
// センサから読む部分（src/Moves.cpp の untilColor）は実機がないと試せないが、
// 「このHSV値は何色か」という判断はここで固定できる。
// しきい値を変えたらこのテストも一緒に直すこと。
#include "../src/Color.hpp"

#include <cassert>
#include <cstdio>

int main() {
  using kait::Color;
  using kait::classifyColor;

  // 暗ければ色相にかかわらず黒
  assert(classifyColor(0, 0, 0) == Color::Black);
  assert(classifyColor(220, 90, 5) == Color::Black);

  // 色みが無く明るければ白
  assert(classifyColor(0, 0, 90) == Color::White);
  assert(classifyColor(200, 10, 70) == Color::White);

  // 赤は0度をまたぐ
  assert(classifyColor(0, 80, 70) == Color::Red);
  assert(classifyColor(355, 80, 70) == Color::Red);
  assert(classifyColor(15, 80, 70) == Color::Red);

  assert(classifyColor(60, 80, 80) == Color::Yellow);
  assert(classifyColor(120, 70, 60) == Color::Green);
  assert(classifyColor(240, 70, 60) == Color::Blue);

  // 色みが薄い灰色は、白でも黒でもないので色を決めない
  assert(classifyColor(120, 20, 40) == Color::None);
  // 範囲のすき間（水色）も決めない
  assert(classifyColor(182, 80, 70) == Color::None);

  // 境目：黒と、その1つ上
  assert(classifyColor(120, 70, kait::kBlackMaxV) == Color::Black);
  assert(classifyColor(120, 70, kait::kBlackMaxV + 1) == Color::Green);

  std::printf("test_color: OK\n");
  return 0;
}
