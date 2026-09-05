// ET相撲の台本。doc/sumo.md の動作シーケンスと1対1に対応する。
//
// 走る順番・調整値はこのファイルを上から読めば分かる。
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include <algorithm>
#include <cmath>

#include "Plans.hpp"

namespace kait {

namespace {

// ══ 実機で合わせるのはここだけ ═══════════════════════════════════════
// 1. 移動（ライントレース）
constexpr int kMovePower = 40;
constexpr double kMoveMm = 100.0;

// 3. ボトル探索（その場で回りながら距離センサで探す）
constexpr int kScanPower = 25;
constexpr double kScanStepDeg = 30.0;   // 1回に回る角度
constexpr double kMaxScanDeg = 180.0;   // ここまで回っても見つからなければあきらめる
constexpr double kPauseSec = 0.3;       // 回るのをやめて距離センサを見る時間
constexpr int kBottleMm = 200;          // これより近ければボトルがあるとみなす
constexpr int kRequiredHits = 2;        // 1回の停止で何回検知できたら「発見」とするか
constexpr double kIgnoreLineBelowDeg = 20.0;  // 開始直後は黒線を無視する（まだ右ラインの上）
constexpr double kLineMarginDeg = 10.0;       // 回りきる直前も黒線を無視する

// 5. ボトルへの接近
constexpr int kApproachPower = 35;
constexpr int kApproachStopMm = 80;   // 距離センサでここまで近づいたら止まる
constexpr double kApproachMaxMm = 400.0;  // 距離センサが不安定なときの保険

// 7. 押し出し
constexpr int kPushPower = 40;
// ═════════════════════════════════════════════════════════════════════

bool onBlackLine() {
  return robot().color.getReflection() <= robot().targetBrightness;
}

// ボトル探索。30度ずつ回っては0.3秒止まって距離センサで探す、を繰り返す。
// 「ボトルを見つけた」「黒線を踏んだ」「180度回りきった」のどれかで終わる。
//
// 1つの区間の中でやること（回る⇄止まる）が入れ替わるので、
// 台本の1行では書けない。こういうときだけクラスを書いて .move() で差し込む。
class BottleScan {
 public:
  void begin() {
    turning_ = true;
    segmentEndDeg_ = kScanStepDeg;
    hits_ = 0;
    found_ = false;
    finished_ = false;
  }

  // 毎周期呼ばれる
  void tick() {
    const double turnedDeg = std::abs(robot().stepDeg);

    // 黒線を踏んだら終わり。ただし開始直後と、回りきる直前は無視する。
    if (turnedDeg >= kIgnoreLineBelowDeg && turnedDeg <= kMaxScanDeg - kLineMarginDeg &&
        onBlackLine()) {
      robot().print("  探索: 黒線を踏んだので終了（未発見）\n");
      finished_ = true;
      return;
    }

    if (turning_) {
      if (turnedDeg >= segmentEndDeg_) {
        // 決めた角度まで回ったので、止まって探すほうへ切り替える
        turning_ = false;
        pauseEndSec_ = robot().stepSec + kPauseSec;
        hits_ = 0;
        robot().stop();
        return;
      }
      spin();
      return;
    }

    // 止まって距離センサを見る
    robot().stop();
    const int32_t distanceMm = robot().sonar.getDistance();
    if (distanceMm > 0 && distanceMm <= kBottleMm) {
      ++hits_;
    }
    if (hits_ >= kRequiredHits) {
      found_ = true;
      bottleDeg_ = robot().headingDeg;
      finished_ = true;
      robot().print("  探索: ボトル発見（向き %d度 / 距離 %dmm）\n", static_cast<int>(bottleDeg_),
                    static_cast<int>(distanceMm));
      return;
    }
    if (robot().stepSec >= pauseEndSec_) {
      if (segmentEndDeg_ >= kMaxScanDeg) {
        robot().print("  探索: %d度まで回ったが見つからなかった\n", static_cast<int>(kMaxScanDeg));
        finished_ = true;
        return;
      }
      segmentEndDeg_ = std::min(kMaxScanDeg, segmentEndDeg_ + kScanStepDeg);
      turning_ = true;
    }
  }

  bool finished() const { return finished_; }
  bool found() const { return found_; }
  double bottleDeg() const { return bottleDeg_; }

 private:
  // Lコースは左まわり、Rコースは右まわりに探す（フィールドが線対称のため）
  void spin() {
    const int power = robot().leftCourse ? kScanPower : -kScanPower;
    robot().motor.setPower(-power, power);  // 正の値で左まわり
  }

  bool turning_ {true};
  double segmentEndDeg_ {0.0};  // ここまで回ったら止まって探す
  double pauseEndSec_ {0.0};
  int hits_ {0};
  bool found_ {false};
  bool finished_ {false};
  double bottleDeg_ {0.0};
};

BottleScan scan;

}  // namespace

void makeSumoPlan(Plan& plan) {
  // Lコース=+1 / Rコース=-1。フィールドがLコースと線対称なので、
  // 向きにこの符号を掛けるだけで両コースに対応できる。
  const double side = robot().leftCourse ? 1.0 : -1.0;

  // ボトルが見つからなかったら、以降の区間は飛ばして終わる。
  // （見つからないまま押し出しに行くと、ボトルのない方向へ突っ込むため）
  auto notFound = [] { return !scan.found(); };

  // 1. 右ラインの青マーカーから、決めた距離だけライントレースする
  plan.step("1_移動")
      .lineTrace(kMovePower)
      .untilMm(kMoveMm);

  // 2. 黒ラインと平行（前方＝0度）に向き直る
  plan.step("2_姿勢補正")
      .turnTo(0);

  // 3. その場で回りながらボトルを探す
  plan.step("3_探索")
      .onStart([] { scan.begin(); })
      .move([] { scan.tick(); })
      .until([] { return scan.finished(); }, "探索おわり");

  // 4. 見つけた向きへ向き直る
  plan.step("4_向き直り")
      .skipIf(notFound)
      .turnTo([] { return scan.bottleDeg(); });

  // 5. ボトルへまっすぐ近づく。本命は距離センサ、保険が走行距離。
  plan.step("5_接近")
      .skipIf(notFound)
      .straight(kApproachPower)
      .until([] { const int32_t mm = robot().sonar.getDistance();
                  return mm > 0 && mm <= kApproachStopMm; }, "ボトルに接近")
      .untilMm(kApproachMaxMm);

  // 6. 押し出す方向（コースの左側）へ向き直る
  plan.step("6_押出姿勢")
      .skipIf(notFound)
      .turnTo(side * 90.0);

  // 7. 黒ラインに届くまで押し出す
  plan.step("7_押出")
      .skipIf(notFound)
      .straight(kPushPower)
      .untilBlackLine();

  // TODO: 3でボトルが見つからなかったときの代替フロー（円の総当たり走査）は未実装。
  //       いまは4以降を飛ばして走行を終える。
}

}  // namespace kait
