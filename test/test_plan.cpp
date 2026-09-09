// 台本(Plan)の実行順序のテスト。実機もSPIKE-RTも要らない。
//
//   make test
//
// 見ているのは「区間を順に実行し、終了条件が成立したら次へ進む」という
// src/Plan.cpp の骨格だけ。走り方（src/Moves.cpp）は実機がないと試せない。
#include "fake/Robot.hpp"  // 本物の src/Robot.hpp の代わり

#include "../src/Plan.cpp"  // 仕組みそのものをテストするので直接取り込む

#include <cassert>
#include <cstdio>
#include <string>

namespace kait {

Robot& robot() {
  static Robot instance;
  return instance;
}

}  // namespace kait

namespace {

std::string trace;  // 実行された順番の記録

void reset() {
  trace.clear();
  kait::robot() = kait::Robot{};
}

// 区間を順に実行し、終わったら次へ進む
void testRunsInOrder() {
  reset();
  kait::Plan plan;
  plan.step("A").move([] { trace += "a"; }).untilMm(100.0);
  plan.step("B").move([] { trace += "b"; }).untilSec(1.0);

  plan.tick();  // Aを開始して1周期
  plan.tick();
  assert(trace == "aa");

  kait::robot().stepMm = 100.0;  // Aの終了条件が成立
  plan.tick();
  assert(trace == "aa");                      // 終わる周期では走らない
  assert(kait::robot().stopCount == 1);       // 区間の終わりでモータを止める

  plan.tick();  // Bを開始
  assert(trace == "aab");
  assert(!plan.finished());

  kait::robot().stepSec = 1.0;
  plan.tick();
  assert(plan.finished());
}

// 終了条件は書いた順に見る（先に書いたものが優先）
void testFirstConditionWins() {
  reset();
  kait::Plan plan;
  plan.step("A")
      .move([] { trace += "a"; })
      .until([] { trace += "1"; return true; }, "本命")
      .until([] { trace += "2"; return true; }, "保険");

  plan.tick();
  assert(trace == "1");  // 先に書いた条件で終わり、2つ目は見に行かない
  assert(plan.finished());
}

// skipIf が真の区間は開始もしない
void testSkipIf() {
  reset();
  kait::Plan plan;
  plan.step("A").skipIf([] { return true; }).move([] { trace += "a"; }).untilSec(1.0);
  plan.step("B").move([] { trace += "b"; }).untilSec(1.0);

  plan.tick();
  assert(trace == "b");
  assert(kait::robot().startStepCount == 1);  // 開始したのはBだけ
}

// 終了条件を書き忘れた区間は、走らせずに飛ばす（永久に走り続けさせない）
void testStepWithoutConditionIsSkipped() {
  reset();
  kait::Plan plan;
  plan.step("A").move([] { trace += "a"; });
  plan.step("B").move([] { trace += "b"; }).untilSec(1.0);

  plan.tick();
  assert(trace == "b");
}

// onStart は開始時に1回、watch は毎周期
void testOnStartAndWatch() {
  reset();
  kait::Plan plan;
  plan.step("A")
      .onStart([] { trace += "S"; })
      .watch([] { trace += "w"; })
      .move([] { trace += "a"; })
      .untilMm(10.0);

  plan.tick();
  plan.tick();
  assert(trace == "Swawa");

  kait::robot().stepMm = 10.0;
  plan.tick();
  assert(trace == "Swawaw");  // 終わる周期でも観測はする
}

// untilDeg は左まわり（負の回転）でも成立する
void testUntilDegUsesAbsolute() {
  reset();
  kait::Plan plan;
  plan.step("A").move([] { trace += "a"; }).untilDeg(30.0);

  plan.tick();
  kait::robot().stepDeg = -30.0;
  plan.tick();
  assert(plan.finished());
}

}  // namespace

int main() {
  testRunsInOrder();
  testFirstConditionWins();
  testSkipIf();
  testStepWithoutConditionIsSkipped();
  testOnStartAndWatch();
  testUntilDegUsesAbsolute();
  std::printf("test_plan: OK\n");
  return 0;
}
