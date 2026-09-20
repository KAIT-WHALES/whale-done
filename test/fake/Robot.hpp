// テスト用の偽の走行体。実機なしで src/Plan.cpp を動かすために使う。
// src/Robot.hpp と同じガード名を先に定義することで、本物の代わりに使われる。
#ifndef KAIT_ROBOT_HPP
#define KAIT_ROBOT_HPP

namespace kait {

struct Robot {
  // 区間が始まってからの進み具合（テストが自由に書き換える）
  double stepMm {0.0};
  double stepDeg {0.0};
  double stepSec {0.0};

  int startStepCount {0};
  int stopCount {0};

  void startStep() {
    stepMm = 0.0;
    stepDeg = 0.0;
    stepSec = 0.0;
    ++startStepCount;
  }
  void stop() { ++stopCount; }
  bool prepareForRun() { return true; }
  void print(const char*, ...) {}
};

Robot& robot();

}  // namespace kait

#endif  // KAIT_ROBOT_HPP
