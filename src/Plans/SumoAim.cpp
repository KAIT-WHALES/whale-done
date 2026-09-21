// 相撲で「ボトルの方を向く」角度を、実機で合わせ込む台本。手順は doc/sumo-aim.md。
//
// 本番(src/Plans/Sumo.cpp)の探索と接近をそのまま呼び、ボトルの方を向いたところで
// いったん止まる。PCのキーボード（ログと同じBluetoothシリアル）か本体のボタンで
// 向きを直し、直した角度を覚えてから、ボトルを取りに行って黒線まで押し出す。
// これを何回かくり返し、最後に params/Sumo.yml の kBearingOffsetDeg の提案値を出す。
//
// 誤差の測定（src/Plans/Calib.cpp）と同じで、本番の台本とは混ぜない。
#include "Plans.hpp"

#include <cmath>
#include <cstdio>

namespace kait {

namespace {

// 実機で合わせる値は params/SumoAim.yml にある。
// 編集は make params（ブラウザ）か params/SumoAim.yml を直接。下のヘッダは make build が作り直す。
#include "generated/SumoAim.params.hpp"

// 区間をまたいで覚えておく値（台本の中ではクラスを作らない）。
double aimCommandedDeg = 0.0;  // 本番が向き直ろうとした向き。直した角度はこことの差で測る
double aimGapDeg = 0.0;        // 直し始める前に、指示した向きからどれだけ残っていたか
double aimTargetDeg = 0.0;     // いま向かわせている向き（手で動かす目標）
bool aimSettled = true;        // 指示した向きに着いた（次に指示が変わるまで動かさない）
bool aimConfirmed = false;     // 確定された

// 押した瞬間だけ数えるための、前の周期のボタンの状態
bool leftWasPressed = false;
bool rightWasPressed = false;
bool centerWasPressed = false;

// 測った「手で直した角度」のまとめ
int aimCount = 0;
double aimSum = 0.0;
double aimMin = 0.0;
double aimMax = 0.0;

// 溜まっているキーを読み捨てる（前の区間で打ったキーが次の区間に効かないように）
void drainKeys() {
  while (robot().keyboard.readKey() != 0) {
  }
}

// 向きの指示を deg だけ動かす（+で左、-で右。robot().headingDeg と同じ向き）。
// 打つたびに「ここまでいくつ直したか」を出す（画面を見ながら合わせられるように）。
void nudge(double deg) {
  aimTargetDeg = normalizeDeg(aimTargetDeg + deg);
  aimSettled = false;
  robot().print("  %s%.1f度 → ここまで %+.1f度\n", deg > 0.0 ? "左へ" : "右へ", std::abs(deg),
                normalizeDeg(aimTargetDeg - aimCommandedDeg));
}

// キーボードと本体のボタンを読む。
void readCommands() {
  for (char key = robot().keyboard.readKey(); key != 0; key = robot().keyboard.readKey()) {
    switch (key) {
      case 'a': nudge(kAimNudgeDeg); break;
      case 'd': nudge(-kAimNudgeDeg); break;
      case 'A': nudge(kAimCoarseDeg); break;
      case 'D': nudge(-kAimCoarseDeg); break;
      case '\r':
      case '\n':
      case ' ': aimConfirmed = true; break;
      default: break;  // 打ち間違いは何もしない
    }
  }

  // ボタンは押した瞬間だけ数える（押しっぱなしで回り続けないように）
  const bool left = robot().button.isLeftPressed();
  const bool right = robot().button.isRightPressed();
  const bool center = robot().button.isCenterPressed();
  if (left && !leftWasPressed) nudge(kAimNudgeDeg);
  if (right && !rightWasPressed) nudge(-kAimNudgeDeg);
  if (center && !centerWasPressed) aimConfirmed = true;
  leftWasPressed = left;
  rightWasPressed = right;
  centerWasPressed = center;
}

// 手で直している間の走り方。指示された向きまでその場で回り、着いたら止まったまま待つ。
void aimMove() {
  readCommands();

  const double diff = normalizeDeg(aimTargetDeg - robot().headingDeg);
  if (aimSettled || std::abs(diff) <= kAimToleranceDeg) {
    aimSettled = true;
    robot().motor.setPower(0, 0);
    return;
  }
  // 正のoutputは headingDeg が増える向き（左まわり）。src/Moves.cpp の turnTo と同じ符号
  const int output = (diff > 0.0) ? kAimTurnPower : -kAimTurnPower;
  robot().motor.setPower(-output, output);
}

// 走行体とボトルを置き直すのを待つ区間。
// 押下と解放を別の区間にするので、長押しで次の待ちまで進んでしまうことがない。
void addResetWait(Plan& plan, const char* name) {
  plan.step(name)
      .stay()
      .onStart([] {
        drainKeys();
        robot().print("走行体を団子の青へ、力士ボトルを円の中へ置き直してください。"
                      "置いたら中央ボタン（かEnter）で次の回へ進みます。\n");
        robot().display.showChar('P');  // Place
      })
      .until([] { return robot().button.isCenterPressed() || robot().keyboard.readKey() != 0; },
             "置き直しが済んだ");
  plan.step("_ボタンを離す").stay().until([] { return !robot().button.isCenterPressed(); },
                                         "ボタンが離された");
}

}  // namespace

void makeSumoAimPlan(Plan& plan) {
  plan.step("0_はじめに").stay().onStart([] {
    aimCount = 0;
    aimSum = 0.0;
    robot().print("── 相撲の向きの合わせ込みをはじめます（doc/sumo-aim.md）──\n");
    robot().print("探索してボトルの方を向いたところで止まります。ボトルの正面を向くまで直してください。\n");
    robot().print("  キーボード: a=左へ%.1f度  d=右へ%.1f度  A=左へ%.1f度  D=右へ%.1f度  Enter=確定\n",
                  kAimNudgeDeg, kAimNudgeDeg, kAimCoarseDeg, kAimCoarseDeg);
    robot().print("  本体ボタン: 左=左へ  右=右へ  中央=確定（押すと機体がずれるのでキーボードが望ましい）\n");
    robot().print("  左右は走行体から見た左右。a を打つと走行体が左へ回る。\n");
    robot().print("確定すると、そのままボトルを取りに行って黒線まで押し出します。これを%d回くり返します。\n",
                  kAimTrials);
    robot().display.showChar('A');  // Aim
  }).untilSec(0.5);

  for (int trial = 1; trial <= kAimTrials; ++trial) {
    char name[32];

    // 1〜3. 団子の青から探索して、ボトルの方位へ向く（本番とまったく同じ区間）
    addSumoSearchSteps(plan);

    // ここで止まって、人が向きを直す。見つからなかった回は直しようがないので飛ばす。
    auto notFound = [] { return !sumoBottleFound(); };

    std::snprintf(name, sizeof(name), "%d_手動調整", trial);
    plan.step(name)
        .skipIf(notFound)
        .onStart([trial] {
          drainKeys();
          // 測るのは「本番が向こうとした向き」とのずれ。実際に向いた角度との差にすると、
          // 向き直りの許容差（src/Moves.cpp の turnTo。既定9度）の残りが毎回混ざる。
          aimCommandedDeg = sumoBottleTargetDeg();
          aimGapDeg = normalizeDeg(robot().headingDeg - aimCommandedDeg);
          aimTargetDeg = robot().headingDeg;
          aimSettled = true;
          aimConfirmed = false;
          leftWasPressed = robot().button.isLeftPressed();
          rightWasPressed = robot().button.isRightPressed();
          centerWasPressed = robot().button.isCenterPressed();
          robot().print("\n── %d回目/%d回: ボトルの正面を向くまで直してください（a/d、A/D、Enterで確定）──\n",
                        trial, kAimTrials);
          robot().display.showNumber(trial);
        })
        .move(aimMove)
        .until([] { return aimConfirmed; }, "確定された");

    // 直した角度を記録して出す。これが kBearingOffsetDeg に足す量そのものになる
    // （kBearingOffsetDeg も headingDeg と同じで、+が左）。
    std::snprintf(name, sizeof(name), "%d_調整の結果", trial);
    plan.step(name).stay().skipIf(notFound).onStart([trial] {
      const double adjustDeg = normalizeDeg(robot().headingDeg - aimCommandedDeg);
      if (aimCount == 0 || adjustDeg < aimMin) aimMin = adjustDeg;
      if (aimCount == 0 || adjustDeg > aimMax) aimMax = adjustDeg;
      ++aimCount;
      aimSum += adjustDeg;
      // この1行が1回ぶんの測定結果。offset は測ったときに入っていた補正値、
      // turnGap は向き直りが指示からどれだけ残して止まっていたか（補正値では直らないぶん）
      robot().print("SUMOAIM trial=%d adjust=%+.1f turnGap=%+.1f offset=%.1f suggest=%.1f\n", trial,
                    adjustDeg, aimGapDeg, sumoBearingOffsetDeg(),
                    sumoBearingOffsetDeg() + adjustDeg);
    }).untilSec(0.1);

    // 4〜6. 合わせた向きのままボトルへ近づいて、黒線まで押し出す（本番とまったく同じ区間）。
    //       ここで押し出せるかどうかが、合わせた角度が正しいかの答えになる。
    addSumoPushSteps(plan);

    std::snprintf(name, sizeof(name), "%d_次の回へ", trial);
    addResetWait(plan, name);
  }

  plan.step("9_おわり").stay().onStart([] {
    robot().stop();
    robot().print("\n── 合わせ込みおわり ──\n");
    if (aimCount == 0) {
      robot().print("1回も測れませんでした（ボトルを見つけられていない）。doc/sumo-aim.md を読んでください。\n");
      robot().display.scrollText("AE", 100);  // Aim End
      return;
    }
    const double meanDeg = aimSum / aimCount;
    robot().print("手で直した角度: 平均 %+.1f度（%+.1f 〜 %+.1f、%d回）\n", meanDeg, aimMin, aimMax,
                  aimCount);
    robot().print("SUMOAIM suggest kBearingOffsetDeg=%.1f （いまは %.1f）\n",
                  sumoBearingOffsetDeg() + meanDeg, sumoBearingOffsetDeg());
    robot().print("この値を params/Sumo.yml の kBearingOffsetDeg に入れて、make build && make upload。\n");
    robot().print("最小と最大の差が大きいときは、取付角ではなく探索のばらつき（doc/sumo-aim.md）。\n");
    robot().display.scrollText("AE", 100);  // Aim End
  }).untilSec(1.0);
}

}  // namespace kait
