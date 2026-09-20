// ボトルデリバリーの台本。doc/delivery.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <memory>

#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// doc/delivery.md 冒頭の警告どおり、以下は動画から読み取った暫定値であり
// 実測値ではない。試走会で実測して差し替える前提。

// 1. アーム上げ
// 原点合わせ後の機械的下限を0度とする。実機確認に合わせて130度まで上げる。
constexpr double kArmRaisedDeg = 150.0;
constexpr int kArmPower = 55;
constexpr double kArmRaiseTimeoutSec = 3.0;

// 2. ボトル色識別（アームを上げたまま直進する。ライントレースは不可）
constexpr int kPickupPower = 40;
constexpr double kPickupMaxMm = 400.0;
// 何tick続けて同じ色を見たら確定するかは src/Moves.cpp の kColorHits（青線の検知も同じ）

// 3. アーム下げ（機械的な0より深く狙って下限へ押し当て、確実にコース面へ戻す。実測値）
// ボトルを掴んだ後は、原点位置（完全に下がった位置）へ戻す。
// 下限へ押し当てる形なので、ボトルの重さなどで目標角度まで届かないことがある。
// 押し当たって止まったら（.untilArmStall）そこで次へ進み、時間切れはその保険。
constexpr double kArmLoweredDeg = 0.0;
constexpr double kArmLowerTimeoutSec = 4.0;

// 4. 運搬（青線を数えながらライントレースし、ボトルの色に応じた本数目で曲がる）
constexpr int kCarryPower = 45;
constexpr int kYellowLineCount = 1;
constexpr int kBlueLineCount = 2;
constexpr int kRedLineCount = 3;
constexpr int kFallbackLineCount = 1;  // 判別失敗時（デリバリー1点狙い）

// 4-b. きついカーブ。powerを下げるだけでは曲がりきれなかったため、
// このカーブだけP（とD）を通常のライントレース（src/Moves.cppのkLineKp等）より強めてある。
constexpr double kCurveKp = 0.85;
constexpr double kCurveKi = 0.0;
constexpr double kCurveKd = 0.03;

// 4. ゾーンへ旋回・進入
constexpr double kZoneTurnDeg = -90.0;
constexpr int kZoneTurnPower = 40;
constexpr int kZoneEntryPower = 40;
constexpr double kZoneEntryMm = 150.0;

// 4-a1. エッジ切り替えのときの、その場での小さなずらし。
// 「いまの向きから何度ずらすか」であって、絶対の向きではない
// （turnTo は絶対の向きなので、ここで使うとライントレースでずれたぶんまで
// 戻そうとして大きく回ってしまう）。
constexpr double kEdgeSwitchDeg = 5.0;  // ずらす角度。実機で合わせる
constexpr int kEdgeSwitchPower = 30;    // その場旋回は25未満だと動かない（src/Moves.cpp）
constexpr double kEdgeSwitchTimeoutSec = 1.5;  // 保険。回れていなくても区間を抜ける

// 5. リリース後退
constexpr int kReleasePower = 40;
constexpr double kIgnoreLineBelowMm = 30.0;  // 後退直後はまだゾーン上にいるので黒線判定を無視する
constexpr double kMaxReleaseBackMm = 400.0;

// 6. 姿勢復帰
constexpr int kFinishTurnPower = 40;

// 7. 青エリアの前の青線へ戻る。どの色のゾーンへ運んだあとでも、同じ青線で終わらせる。
constexpr int kReturnPower = 35;
// いま乗っている青線から抜けきる距離。青線1本ぶんの長さより長く、青線の間隔より短くする。
// 乗ったままだと、その青線をもう1本と数え直してしまう。
constexpr double kClearBlueLineMm = 150.0;
// 保険：この距離まで動いても次の青線が見つからなければ打ち切る（青線の間隔より十分長く）。
constexpr double kReturnMaxMm = 500.0;

// 10. 終了姿勢。左右を逆転させたその場旋回で180度回す（ジャイロの目標角へ向き直る
// turnTo だと、真後ろは左右どちらへ回っても同じ距離で回る向きが決まらないため）。
constexpr int kFinishSpinPower = 40;
constexpr double kFinishSpinDeg = 180.0;
constexpr double kFinishSpinMaxSec = 5.0;  // 回りきらなかったときの保険（turnTo の時間切れと同じ役目）

// 11. 停止
constexpr double kStopSec = 0.5;
// ═════════════════════════════════════════════════════════════════

// 手順2で確定したボトルの色。確定しなければ None のまま（手順4はフォールバックの本数で曲がる）。
Color bottleColor = Color::None;

// ボトルの色から、曲がるべき青線の本数目を決める。
// 判別失敗（None・黒・白・緑）はデリバリー1点狙いで黄と同じ2本目に倒す。
int targetBlueLineCount(Color color) {
  switch (color) {
    case Color::Yellow: return kYellowLineCount;
    case Color::Blue:   return kBlueLineCount;
    case Color::Red:    return kRedLineCount;
    default:            return kFallbackLineCount;
  }
}

// ボトルを置いた青線から、青エリア（青のドロップゾーン）の前の青線まで、
// あと何本ぶん移動すればよいか。+なら運搬してきた向きへ進む、-なら向きを反転して戻る。
// 黄=1本目なら+1／青=2本目なら0（移動なし）／赤=3本目なら-1。
int blueLineDelta() {
  return kBlueLineCount - targetBlueLineCount(bottleColor);
}

}  // namespace

// デリバリーが終わったとき走行体が乗っている青線は、ボトルの色によらず
// 青エリアの前の青線（kBlueLineCount本目）で固定。ET相撲がお団子へ戻る際に、
// 同じ本数だけ青線を数えて戻るのに使う（Sumo.cpp 側の実装は今回のスコープ外）。
int deliveryBlueLineCount() {
  return kBlueLineCount;
}

void makeBottleCarryPlan(Plan& plan) {
  // Lコース=-1 / Rコース=+1。ドロップゾーンへ曲がる向きに掛ける。
  const double side = robot().courseSign();

  // なぞるエッジ。走り出しはLコースが左エッジ、Rコースが右エッジ。
  const Edge startEdge = (side == 1.0) ? Edge::Left : Edge::Right;
  // 1本目の青線を越えたら、そこから先は反対側のエッジをなぞる。
  const Edge flippedEdge = (startEdge == Edge::Left) ? Edge::Right : Edge::Left;

  // ゾーンへ旋回する直前の向き。姿勢復帰(6)で戻す先として使う。
  auto preTurnDeg = std::make_shared<double>(0.0);

  // 1. アームを上げる。カラーセンサが前方（ボトル側）を向く。
  plan.step("1_アーム上げ")
      .armTo(kArmRaisedDeg, kArmPower)
      .untilSec(kArmRaiseTimeoutSec);

  // 2. アームを上げたまま直進し、前方のボトルの色を読む。
  //    アームが上がっている間はライントレースできないため直進で進む
  //    （アームは手順1の角度のまま保持されている）。
  //    赤・青・黄のどれかが確定したら、その色を bottleColor に残して止まる。
  plan.step("2_ボトル色識別")
      .straight(kPickupPower)
      .untilColor({Color::Red, Color::Yellow, Color::Blue}, bottleColor)
      .untilMm(kPickupMaxMm);

  plan.step("ボトルを落とさないように少し後退")
      .straight(-kPickupPower)
      .untilMm(60.0);

  // 3. アームを下げてボトルを掴む。センサがコース面に戻る。
  //    下限（原点）へ押し当てる形なので、目標角度まで届かないことがある。
  //    押し当たって止まったら（.untilArmStall）、時間切れを待たずに次へ進む。
  plan.step("3_アーム下げ")
      .armTo(kArmLoweredDeg, kArmPower)
      .untilArmStall()
      .untilSec(kArmLowerTimeoutSec);

  // 4-a. 1本目の青線まで運搬する（走り出しのエッジ）。
  plan.step("4-a_1本目までの青線まで運搬")
         .lineTrace(45, startEdge, kCurveKp, kCurveKi, kCurveKd)
        .untilColor(Color::Blue);

  plan.step("青抜けて安定するまでまつ")
        .lineTrace(kCarryPower, startEdge)
        .untilMm(100.0);

  // 新しいエッジ側へ、その場で少しだけずらす（回る量そのものを指定する）。
  // Edge は「センサから見て線がある側」なので、Edge::Left へ移るなら右へ、
  // Edge::Right へ移るなら左へずらす。実機で逆へ回るなら符号を入れ替える。
  plan.step("4-a1_エッジ切り替え")
        .spin(flippedEdge == Edge::Left ? kEdgeSwitchPower : -kEdgeSwitchPower)
        .untilDeg(kEdgeSwitchDeg)
        .untilSec(kEdgeSwitchTimeoutSec);

  // 1本目の青線を越えたところで、なぞるエッジを反対側へ入れ替える。
  plan.step("テスト距離指定直進")
        .lineTrace(60, flippedEdge, 0.5, kCurveKi, kCurveKd)
        .untilMm(1300.0);

  // 4-b. きついカーブまで運搬する。powerを下げるだけでは曲がりきれないため、PIDも強める。
  plan.step("4-b_きついカーブまで運搬")
      .lineTrace(30, flippedEdge, 0.75, kCurveKi, kCurveKd)
      .untilMm(899.0);

  // 4-c. ボトルカラーに対応した青線の本数目まで運搬する。
  plan.step("4-c_ボトルカラーに対応した青線の本数目まで運搬")
      .lineTrace(35.0, flippedEdge)
      .untilColorCount(Color::Blue, [] { return targetBlueLineCount(bottleColor); });

  // 5. ドロップゾーンの方へ旋回する（L/Rコースで向きが反転する）。
  //    運搬(4)のライントレースでどれだけ曲がっていても、そのときの向きから
  //    見た相対90度で曲がる（絶対角度の90度ではない）。
  plan.step("5_ゾーンへ旋回")
      .onStart([preTurnDeg] { *preTurnDeg = robot().headingDeg; })
      .turnTo([preTurnDeg, side] { return normalizeDeg(*preTurnDeg + side * kZoneTurnDeg); },
              kZoneTurnPower);

  // 6. ボトルを置く位置まで前進する。
  plan.step("6_ゾーンへ前進")
      .straight(kZoneEntryPower)
      .untilMm(kZoneEntryMm);

  // 7. ボトルはその場に置いたまま、後退するだけで離れる。
  //    絶対制約：判定はリザルトポイント提示時なので、置いた後に触れて
  //    倒すと不成立になる。アームは動かさない。
  //    開始直後はまだゾーン上（黒線の外）にいるため、一定距離下がるまでは
  //    黒線判定を無視する。
  plan.step("7_リリース後退")
      .straight(-kReleasePower)
      .untilMm(130.0)
    //   .untilBlackLine(kIgnoreLineBelowMm)  // 黒線を再検知
      .untilMm(kMaxReleaseBackMm);

  // 8. 後退で向いた向きと逆へその場旋回し、ライントレースへ復帰できる姿勢に戻す。
  plan.step("8_姿勢復帰")
      .turnTo([preTurnDeg] { return *preTurnDeg; }, kFinishTurnPower);

  // 9. どの色のゾーンへ運んだあとでも、青エリアの前の青線（kBlueLineCount本目）で終わるよう、
  //    ライン上を移動する。次のETラリーへ渡す位置を、色によらず1点に揃えるため。
  //    黄=1本目なら運搬してきた向きへ1本ぶん進み、赤=3本目なら1本ぶん後退して入り直す。
  //    青=2本目はもう目的の青線の上なので、9-a〜9-f をすべて飛ばす。
  //    最後は必ず「運搬してきた向きへ進みながら青線に入る」形で止め、止まる位置を揃える。
  //    なぞるエッジは運搬の終盤と同じ（4-a1で入れ替えたあとの flippedEdge）。

  // 9-a. 足りない側（黄）：いま乗っている青線をもう1本と数えないよう、まず抜ける。
  plan.step("9-a_青線を抜ける")
      .skipIf([] { return blueLineDelta() <= 0; })
      .lineTrace(kReturnPower, flippedEdge)
      .untilMm(kClearBlueLineMm);

  // 9-b. 足りない側（黄）：足りないぶんの青線を数えて、青エリアの前の青線で止まる。
  plan.step("9-b_青エリアの前の青線まで進む")
      .skipIf([] { return blueLineDelta() <= 0; })
      .lineTrace(kReturnPower, flippedEdge)
      .untilColorCount(Color::Blue, [] { return blueLineDelta(); })
      .untilMm(kReturnMaxMm);  // 保険：見つからなくても止まる

  // 9-c. 行き過ぎた側（赤）：向きは変えずに後退で戻る。その場で180度回すとカラーセンサが
  //      車体の反対側（約140mm先）へ移ってしまい、青線との位置関係が変わるため。
  //      まず、いま乗っている青線から抜ける。
  plan.step("9-c_青線を抜ける（後退）")
      .skipIf([] { return blueLineDelta() >= 0; })
      .straight(-kReturnPower)
      .untilMm(kClearBlueLineMm);

  // 9-d. 行き過ぎた側（赤）：行き過ぎたぶんの青線を数えながら後退する。
  plan.step("9-d_青エリアの前の青線まで後退")
      .skipIf([] { return blueLineDelta() >= 0; })
      .straight(-kReturnPower)
      .untilColorCount(Color::Blue, [] { return -blueLineDelta(); })
      .untilMm(kReturnMaxMm);  // 保険：見つからなくても止まる

  // 9-e. 行き過ぎた側（赤）：その青線をいったん通り過ぎるまで下がる。
  plan.step("9-e_青線を通り過ぎるまで後退")
      .skipIf([] { return blueLineDelta() >= 0; })
      .straight(-kReturnPower)
      .untilMm(kClearBlueLineMm);

  // 9-f. 行き過ぎた側（赤）：黄と同じ入り方（運搬してきた向きへ進みながら）で青線に入り直す。
  plan.step("9-f_青エリアの前の青線へ入り直す")
      .skipIf([] { return blueLineDelta() >= 0; })
      .lineTrace(kReturnPower, flippedEdge)
      .untilColorCount(Color::Blue, 1)
      .untilMm(kReturnMaxMm);  // 保険：見つからなくても止まる

  // 10. 来た向きと逆（ガレージ側＝スタートと反対側）へ180度その場旋回（左右のモータを
  //     逆転させて回る）して向く。ここは色によらず、青エリアの前の青線の上で行う。
  //     ドロップゾーンとは反対まわりに回す（.spin は +で右まわり。ゾーンへの旋回(5)が
  //     side * -90度なので、その逆まわりが -side になる）。
  plan.step("10_終了姿勢")
      .spin(static_cast<int>(-side * kFinishSpinPower))
      .untilDeg(kFinishSpinDeg)
      .untilSec(kFinishSpinMaxSec);

  // 11. 結果を確認できるよう、その場で完全停止する。
  plan.step("11_停止")
      .stay()
      .untilSec(kStopSec);
}

}  // namespace kait
