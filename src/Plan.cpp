// 区間を上から順に実行する仕組み。台本を書くだけなら読まなくてよい。
//
//   毎周期 Plan::tick() が呼ばれ、いまの区間について次の順で処理する。
//     1. .watch() を実行する（観測はいちばん先。終了条件が最新の値を見られるように）
//     2. 終了条件を書いた順に見る。最初に成立したもので区間を終える
//     3. どれも成立しなければ .move() を実行する
#include "Plan.hpp"

#include <cmath>

#include "Robot.hpp"

namespace kait {

// ---------------------------------------------------------------- 区間 --

Step::~Step() {
  // newState() でつないだ覚え書きをまとめて解放する
  while (states_ != nullptr) {
    StateBox* next = states_->next;
    states_->destroy(states_);
    states_ = next;
  }
}

Step& Step::move(Move how) {
  move_ = std::move(how);
  return *this;
}

// 終了条件は1〜3個が普通。1個ぶんから増やし直すとそのたび確保が要るので、
// はじめに2個ぶん取っておく（実機のヒープは32KBしかない。doc/design/memory.md）。
void Step::reserveConditions() {
  if (conditions_.capacity() == 0) {
    conditions_.reserve(2);
  }
}

Step& Step::until(Until condition, const char* reason) {
  reserveConditions();
  conditions_.push_back(Condition{std::move(condition), reason});
  return *this;
}

Step& Step::untilMm(double mm) {
  // しきい値は float にして捕まえる。double のまま捕まえると実機の std::function に
  // 収まらず、区間ごとにヒープのかたまりが1つ増える（Plan.hpp の CaptureLimit）。
  // 進んだ距離の桁（〜3000mm）で float の刻みは0.0002mmで、オドメトリの誤差よりずっと細かい。
  return until([mm = static_cast<float>(mm)] { return robot().stepMm >= mm; }, "距離に到達");
}

Step& Step::untilDeg(double deg) {
  // 左まわりでも右まわりでも「回った量」で見るので絶対値で比べる（しきい値は untilMm と同じ理由で float）
  return until([deg = static_cast<float>(std::abs(deg))] { return std::abs(robot().stepDeg) >= deg; },
               "回転量に到達");
}

Step& Step::untilSec(double sec) {
  // しきい値は untilMm と同じ理由で float（120秒の桁でも刻みは0.00001秒。制御周期は8ms）
  return until([sec = static_cast<float>(sec)] { return robot().stepSec >= sec; }, "時間が経過");
}

Step& Step::onStart(std::function<void()> action) {
  // ふつう1区間に1つなので、入れ物を持たず直に置く。2つ目が来たときだけ繋ぐ
  // （走り方が内部で1つ使うので、台本で書くと2つになる区間がある）。
  if (!onStart_) {
    onStart_ = std::move(action);
    return *this;
  }
  onStart_ = [first = std::move(onStart_), second = std::move(action)] {
    first();
    second();
  };
  return *this;
}

Step& Step::watch(std::function<void()> action) {
  // 観測は「けっして成立しない終了条件」として条件の列に相乗りさせる（reasonはnullptr）。
  // 区間ごとに入れ物をもう1つ持たずに済む。並べた観測どうしの順は書いた順のまま。
  reserveConditions();
  auto at = conditions_.begin();
  while (at != conditions_.end() && at->reason == nullptr) {
    ++at;
  }
  conditions_.insert(at, Condition{[action = std::move(action)] {
                                     action();
                                     return false;
                                   },
                                   nullptr});
  return *this;
}

Step& Step::skipIf(Until condition) {
  skip_ = std::move(condition);
  return *this;
}

Step& Step::keepMoving() {
  // 次の区間も走行動作を持つ場合に限って使う。
  stopAtEnd_ = false;
  return *this;
}

void Step::begin() {
  if (onStart_) {
    onStart_();
  }
}

const char* Step::run() {
  // 観測（reasonがnullptr）は列の先頭に入っているので、書いた順のまま先に走る
  for (auto& condition : conditions_) {
    if (condition.check()) {
      return condition.reason;
    }
  }
  if (move_) {
    move_();
  }
  return nullptr;
}

// ---------------------------------------------------------------- 台本 --

Step& Plan::step(const char* name) {
  steps_.emplace_back(name);
  return steps_.back();
}

void Plan::repeatFrom(std::size_t mark, int times) {
  if (times <= 1 || mark >= steps_.size()) {
    return;
  }
  repeats_.push_back(Repeat{mark, steps_.size(), times - 1});
}

void Plan::clear() {
  steps_.clear();
  repeats_.clear();
  index_ = 0;
  started_ = false;
}

void Plan::tick() {
  // app.cppを変更せず、最初のPlan更新時に走行前準備を行う。
  if (!robot().prepareForRun()) {
    robot().stop();
    index_ = steps_.size();
    started_ = false;
    return;
  }

  // まだ始めていない区間があれば、飛ばすものを飛ばして開始する
  while (!started_ && !finished()) {
    Step& current = steps_[index_];
    if (current.shouldSkip()) {
      robot().print("[%s] skipIfの条件が成立したので飛ばした\n", current.name());
      ++index_;
      continue;
    }
    if (!current.hasCondition()) {
      // 終了条件がないと永久に走り続けてしまうので、走らせずに飛ばす
      robot().print("[%s] 終了条件がないので飛ばした（until...の書き忘れ）\n", current.name());
      ++index_;
      continue;
    }
    robot().startStep();
    current.begin();
    robot().print("[%s] 開始\n", current.name());
    started_ = true;
  }
  if (finished()) {
    return;
  }

  Step& current = steps_[index_];
  const char* reason = current.run();
  if (reason == nullptr) {
    return;
  }

  // 最後の区間は、keepMoving()の有無に関係なく必ず停止する。
  if (current.stopAtEnd() || index_ + 1 >= steps_.size()) {
    robot().stop();
  }
  robot().print("[%s] 終了: %s\n", current.name(), reason);
  ++index_;
  started_ = false;

  // くり返しの終わりまで走り切ったら、印へ戻る。
  // 飛ばされて終わりまで来たときはここを通らないので、.skipIf() でくり返しから抜けられる。
  for (Repeat& repeat : repeats_) {
    if (repeat.remaining > 0 && index_ == repeat.end) {
      --repeat.remaining;
      index_ = repeat.begin;
      robot().print("[くり返し] 先頭へ戻る（残り%d回）\n", repeat.remaining);
      break;
    }
  }
}

}  // namespace kait
