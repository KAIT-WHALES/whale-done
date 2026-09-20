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
// 上げる前に一度止まって、走ってきた慣性を抜く。走行中のまま上げると
// 重心が持ち上がった瞬間に前へつんのめって転ぶため。
constexpr double kPreArmRaiseSettleSec = 1.0;
// 原点合わせ後の機械的下限を0度とする。実機確認に合わせて130度まで上げる。
constexpr double kArmRaisedDeg = 180.0;
constexpr int kArmPower = 80;
constexpr double kArmRaiseTimeoutSec = 8.0;

// 2. ボトル色識別（アームを上げたまま直進する。ライントレースは不可）
constexpr int kPickupPower = 40;
constexpr double kPickupMaxMm = 400.0;
// 何tick続けて同じ色を見たら確定するかは src/Moves.cpp の kColorHits（青線の検知も同じ）

// 3. アーム下げ（機械的な0より深く狙って下限へ押し当て、確実にコース面へ戻す。実測値）
// ボトルを掴んだ後は、原点位置（完全に下がった位置）へ戻す。
// 下限へ押し当てる形なので、ボトルの重さなどで目標角度まで届かないことがある。
// 押し当たって止まったら（.untilArmStall）そこで次へ進み、時間切れはその保険。
constexpr double kArmLoweredDeg = 0.0;
constexpr double kArmLowerTimeoutSec = 2.0;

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
constexpr int kEdgeSwitchPower = 40;    // その場旋回は25未満だと動かない（src/Moves.cpp）
constexpr double kEdgeSwitchTimeoutSec = 1.5;  // 保険。回れていなくても区間を抜ける

// 5. リリース後退
// 黒線／青線はカラーセンサ（車軸より前）で見つけるので、見つけた時点では車体が
// 線より下がりすぎている。そのぶんを戻す距離。実機で合わせる。
constexpr double kAfterReleaseForwardMm = 10.0;
constexpr int kReleasePower = 30;
constexpr double kIgnoreLineBelowMm = 20.0;  // 後退直後はまだゾーン上にいるので黒線判定を無視する
constexpr double kMaxReleaseBackMm = 300.0;

// 6. 姿勢復帰
constexpr int kFinishTurnPower = 40;

// 7. 青エリアの前の青線へ戻る。どの色のゾーンへ運んだあとでも、同じ青線を
// 同じ向き（スタート側）へ抜けたところで終わらせる。
constexpr int kReturnPower = 35;
// 黄のとき、いま乗っている青線（運んだ先の青線）を数えないよう、検知を始める前に
// ライントレースで進む距離。これが無いと、その青線を抜けた時点で成立してしまい、
// 黄のドロップゾーンの前で止まる。青線1本ぶん（約100mm）より長く、
// 次の青線に届かない長さにする。実機で合わせる。
constexpr double kSkipOwnBlueLineMm = 200.0;
// 赤のとき、その場で180度回る前に青線から離しておく距離。180度回るとカラーセンサが
// 車軸をまたいで反対側（車軸〜センサの2倍ぶん）へ移るので、離さずに回るとセンサが
// 青線を飛び越してしまい、回ったあとのライントレースでその青線を見つけられない。
// 「センサが移る距離（車軸〜センサの2倍）＋下の kSettleAfterSpinMm」より長く、
// 青線の間隔（約300mm）＋青線1本ぶんより短くする。
constexpr double kClearBlueLineMm = 250.0;
// 赤のとき、向き直したあと検知を始めるまでにライントレースで走る距離。旋回直後は
// 機体が線からずれていて、青線の上にいるのに線の外（白）を見続けることがあり、
// そのまま検知すると青線の上で成立してしまう。線をなぞり直してから検知を始める。
// 上の kClearBlueLineMm と合わせて、検知の開始が青線を通り過ぎない長さにする。
constexpr double kSettleAfterSpinMm = 100.0;
// 保険：この距離まで走っても目的の青線を抜けられなければ打ち切る。
// いちばん長いのは黄（青線2本ぶん＝約410mm）なので、それより長くしておく。
constexpr double kReturnMaxMm = 600.0;

// 9. 赤のときの180度の向き直し。左右を逆転させたその場旋回で回す（ジャイロの目標角へ
// 向き直る turnTo だと、真後ろは左右どちらへ回っても同じ距離で回る向きが決まらないため）。
constexpr int kFinishSpinPower = 40;
constexpr double kFinishSpinDeg = 180.0;
constexpr double kFinishSpinMaxSec = 5.0;  // 回りきらなかったときの保険（turnTo の時間切れと同じ役目）

// 10. 停止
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

  // アームを上げる前に止まり、ライントレースの慣性を抜く。
  plan.step("アーム上げ前に慣性を抜く")
      .stay()
      .untilSec(kPreArmRaiseSettleSec);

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
        .untilMm(200.0);

  // 新しいエッジ側へ、その場で少しだけずらす（回る量そのものを指定する）。
  // Edge は「センサから見て線がある側」なので、Edge::Left へ移るなら右へ、
  // Edge::Right へ移るなら左へずらす。実機で逆へ回るなら符号を入れ替える。
  plan.step("4-a1_エッジ切り替え")
        .spin(flippedEdge == Edge::Left ? -kEdgeSwitchPower : kEdgeSwitchPower)
        .untilDeg(kEdgeSwitchDeg)
        .untilSec(kEdgeSwitchTimeoutSec);

  // 1本目の青線を越えたところで、なぞるエッジを反対側へ入れ替える。
  plan.step("テスト距離指定直進")
        .lineTrace(60, flippedEdge, 0.5, kCurveKi, kCurveKd)
        .untilMm(1000.0);

  // 4-b. きついカーブまで運搬する。powerを下げるだけでは曲がりきれないため、PIDも強める。
  plan.step("4-b_きついカーブまで運搬")
      .lineTrace(30, flippedEdge, 0.75, kCurveKi, kCurveKd)
      .untilMm(300.0);

  // 4-c. ボトルカラーに対応した青線の本数目まで運搬する。
  plan.step("4-c_ボトルカラーに対応した青線の本数目まで運搬")
      .lineTrace(45, flippedEdge, 0.5, kCurveKi, kCurveKd)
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


  plan.step("7_1リリース後退")
      .straight(-kReleasePower)
      .untilMm(100.0);
  // 7. ボトルはその場に置いたまま、後退するだけで離れる。
  //    絶対制約：判定はリザルトポイント提示時なので、置いた後に触れて
  //    倒すと不成立になる。アームは動かさない。
  //    開始直後はまだゾーン上（黒線の外）にいるため、一定距離下がるまでは
  //    黒線判定を無視する。
  plan.step("7_リリース後退")
      .straight(-kReleasePower)
    //   .untilMm(130.0)
      .untilBlackLine()  // 黒線を再検知
      .untilColor(Color::Blue);//青線を検知
    //   .untilMm(kMaxReleaseBackMm);

  // 7-b. 下がりすぎたぶんを少し進んで戻す。線を見つけるカラーセンサは車軸より前にあるので、
  //      見つけて止まった時点では車体が線より後ろへ行き過ぎている。
  plan.step("7-b_下がりすぎを戻す")
      .straight(kReleasePower)
      .untilMm(kAfterReleaseForwardMm);

  // 8. 線の向き（運搬してきた向き＝スタート側）へ向き直す。9はライントレースで
  //    青線を抜けて終わるので、その走り出しの姿勢を作る。
  plan.step("8_姿勢復帰")
      .turnTo([preTurnDeg] { return *preTurnDeg; }, kFinishTurnPower);

  // 9. どの色のゾーンへ運んだあとでも、青エリアの前の青線（kBlueLineCount本目）を
  //    スタート側（コースの上＝運搬してきた向き）へライントレースで抜けたところで終わる。
  //    終了条件を「青線を抜けた瞬間（青→黒）」に揃えてあるのは、青線の上をライントレースで
  //    走り切ってから止めるため。線と機体が平行になった状態で次のETラリーへ渡せる。
  //    ・黄=1本目：向きはそのまま。いま乗っている青線は検知せずに通り過ぎ、次の青線
  //      （青エリアの前）を抜ける
  //    ・青=2本目：向きはそのまま。いま乗っている青線（青エリアの前）を抜ける
  //    ・赤=3本目：いったん下を向いて青エリアの前の青線を抜け、離れて向き直し、
  //      線をなぞり直してからもう一度その青線を抜ける
  //    なぞるエッジは、スタート側へ進むとき（9-a・9-f）が startEdge、下るとき（9-c・9-d）が
  //    flippedEdge。向きが逆になると同じ線が反対の手に来るので、入れ替える（実機で確認した組み合わせ）。

  // 9-a0. 黄：いま乗っている青線（運んだ先の青線）は数えたくないので、検知を始める前に
  //       そこを通り過ぎるまでライントレースで進む。青はもう目的の青線の上なので進まない。
  plan.step("9-a0_いまの青線を通り過ぎる")
      .skipIf([] { return blueLineDelta() <= 0; })
      .lineTrace(kReturnPower, startEdge)
      .untilMm(kSkipOwnBlueLineMm);

  // 9-a. 黄・青：スタート側を向いたまま、青エリアの前の青線を抜けて終わる。
  plan.step("9-a_青エリアの前の青線を抜ける")
      .skipIf([] { return blueLineDelta() < 0; })
      .lineTrace(kReturnPower, startEdge)
      .untilPastColor(Color::Blue, [] {
        // 青：いま乗っている青線（＝青エリアの前）をそのまま抜けるので1本。
        // 黄：9-a0でいま乗っている青線を通り過ぎているので、残りの差のぶん。
        return blueLineDelta() == 0 ? 1 : blueLineDelta();
      })
      .untilMm(kReturnMaxMm);  // 保険：抜けられなくても止まる

  // 9-b. 赤：行き過ぎているので、いったんコースの下の方を向く。
  //      180度は turnTo だと回る向きが決まらないので、終了姿勢と同じく spin で回す。
  //      回る向きはドロップゾーンと反対まわり（-side）。
  plan.step("9-b_下向きへ反転")
      .skipIf([] { return blueLineDelta() >= 0; })
      .spin(static_cast<int>(-side * kFinishSpinPower))
      .untilDeg(kFinishSpinDeg)
      .untilSec(kFinishSpinMaxSec);  // 保険：回りきらなくても次へ

  // 9-c. 赤：下りながら、行き過ぎたぶんの青線を抜ける。
  plan.step("9-c_青エリアの前の青線まで下る")
      .skipIf([] { return blueLineDelta() >= 0; })
      .lineTrace(kReturnPower, flippedEdge)
      .untilPastColor(Color::Blue, [] { return -blueLineDelta(); })
      .untilMm(kReturnMaxMm);  // 保険：抜けられなくても止まる

  // 9-d. 赤：次のその場旋回でセンサが青線を飛び越さないよう、少しだけ離れる。
  plan.step("9-d_青線から離れる")
      .skipIf([] { return blueLineDelta() >= 0; })
      .lineTrace(kReturnPower, flippedEdge)
      .untilMm(kClearBlueLineMm);

  // 9-e. 赤：スタート側（運搬してきた向き）へ向き直す。9-bで回したのと逆まわりに戻す。
  plan.step("9-e_スタート向きへ反転")
      .skipIf([] { return blueLineDelta() >= 0; })
      .spin(static_cast<int>(side * kFinishSpinPower))
      .untilDeg(kFinishSpinDeg)
      .untilSec(kFinishSpinMaxSec);  // 保険：回りきらなくても次へ

  // 9-e1. 赤：旋回直後は機体が線からずれているので、検知を始める前に線をなぞり直す。
  //       ずれたまま検知すると、青線の上にいるのに線の外（白）を見続けて、
  //       青線の上で「抜けた」が成立してしまう。
  plan.step("9-e1_ライントレースを整える")
      .skipIf([] { return blueLineDelta() >= 0; })
      .lineTrace(kReturnPower, startEdge)
      .untilMm(kSettleAfterSpinMm);

  // 9-f. 赤：黄・青と同じ入り方で、青エリアの前の青線を抜けて終わる。
  plan.step("9-f_青エリアの前の青線を抜ける（赤）")
      .skipIf([] { return blueLineDelta() >= 0; })
      .lineTrace(kReturnPower, startEdge)  // 9-aと同じ向きに進むので、同じエッジ
      .untilPastColor(Color::Blue)
      .untilMm(kReturnMaxMm);  // 保険：抜けられなくても止まる

  // 10. 結果を確認できるよう、その場で完全停止する。
  //     向きはスタート側のまま（9で青線を抜けた向き）。ここで回してしまうと、
  //     ライントレースで線と平行にした姿勢が崩れる。
  plan.step("10_停止")
      .stay()
      .untilSec(kStopSec);
}

}  // namespace kait
