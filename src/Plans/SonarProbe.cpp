// ET相撲の「3_探索」だけを切り出して確かめる台本（走らせ方は doc/sonar-probe.md）。
//
// 本番の3_探索は「旋回しながらTRAWでエコーが出たら止まる」だけなので、
// 実機がうまく止まらないとき **何が起きているか** が分からない。
// この台本は同じ旋回をしながら1周期に1回だけTRAWを読んで全部記録し、
// 走り終わってから
//   ・どの角度でエコーが出たか（＝本番ならどこで止まっていたか）
//   ・いちばん近いのはどの角度か（ボトルの本当の方向）
//   ・センサが実際に何msごとに値を更新しているか
// をBluetoothへ出す。最後に本番と同じ .untilNear() を実際に走らせて突き合わせる。
//
// 置き方: ET相撲の探索開始位置に走行体を置き、ボトルを狙いの角度に置く。
//         黒線で止めたりはしない（最後まで回りきって記録を採る）ので周りを空ける。
#include "Plans.hpp"

#include <cmath>
#include <cstdint>

namespace kait {

namespace {

// ══ 実機で合わせる値 ═══════════════════════════════════════════════
// 旋回は本番（src/Plans/Sumo.cpp の kScanPower / kMaxScanDeg）と同じにする。
// ここを変えたら本番も同じ値に直す（違う条件で測っても本番の役に立たない）。
constexpr int kProbeSpinPower = 25;
constexpr double kProbeScanDeg = 180.0;

// 静止測定の時間。ボトルを正面に置いたまま動かずに測り、値のばらつきを見る
constexpr double kStillSec = 2.0;

// 旋回の打ち切り。回りきれなくても必ず終わらせる（回らないこと自体が結果なので、
// ここで止まらないと何も分からないまま固まってしまう）
constexpr double kSpinTimeoutSec = 20.0;

// 本番の「何周期続けて見えたら発見とするか」（src/Moves.cpp の kSonarHits と同じ値にする）
constexpr int kHitsToTrigger = 1;

// サンプルを1行ずつ出すときの、1周期あたりの行数と間引き。
// Bluetoothが詰まるなら kDumpLinesPerTick を減らすか kDumpEvery を増やす
constexpr int kDumpLinesPerTick = 8;
constexpr int kDumpEvery = 1;

// 凹み（＝ボトル）の中心の求め方。sumo-probe-detect の ScanConfig と同じ既定値。
// ソナーのビームには幅があるので、ボトルは角度方向に幅のある「凹み」として現れる。
// 最小値そのものは凹みの手前の端に寄るため、底の連続区間の中点を採る
constexpr int32_t kDentTolUs = 30;  // 最小TRAWからこの範囲内を「凹みの底」とみなす[µs]
constexpr int kDentGapDeg = 6;      // これ以上あいたら別の凹みとして切る[度]

// 黒線を無視する角度（src/Plans/Sumo.cpp の touchedLine と同じ窓）。
// この台本は黒線で止まらないが、「本番ならここで未発見として終わっていた」角度を出す
constexpr double kIgnoreLineBelowDeg = 20.0;
constexpr double kLineMarginDeg = 10.0;
// ═════════════════════════════════════════════════════════════════

// 8ms周期で kProbeScanDeg 回るあいだのサンプル。足りなければ溢れた印を出す
constexpr int kMaxSamples = 1200;

struct Sample {
  int16_t deciDeg;  // 旋回開始からの角度 [0.1度]（左まわりが+）
  int16_t trawUs;   // TRAWの生値 [µs]。-1=pbioエラー、32767=エコーなし
  uint8_t ref;      // カラーセンサの反射光
};

Sample g_samples[kMaxSamples];
int g_count = 0;
bool g_overflowed = false;

double g_zeroDeg = 0.0;   // 旋回開始時の rotatedDeg。角度はここからの差で見る
int g_primeMs = 0;        // TRAWモードへの切替にかかった時間 [ms]
double g_spanSec = 0.0;   // 記録にかかった時間（更新レートの計算に使う）
int g_dumpIndex = 0;      // サンプル出力の進み具合
bool g_found = false;     // 最後の再現テストで .untilNear() が成立したか

// しきい値ごとの見え方を比べる。いまの getRawPresence は 1行目の条件そのもの
struct Limit {
  int32_t us;
  const char* name;
};
const Limit kLimits[] = {
    {UltrasonicSensor::kRawMaxUs, "いまのgetRawPresence"},
    {14577, "2500mm(DISTL上限)まで"},
    {2915, "500mmまで"},
    {1749, "300mmまで"},
};
constexpr int kLimitCount = static_cast<int>(sizeof(kLimits) / sizeof(kLimits[0]));

int toMm(int32_t us) {
  return static_cast<int>(static_cast<double>(us) * UltrasonicSensor::kSoundMmPerUs);
}

int toDeg(int deciDeg) {
  return static_cast<int>(std::lround(static_cast<double>(deciDeg) / 10.0));
}

void resetBuffer() {
  g_count = 0;
  g_overflowed = false;
  g_spanSec = 0.0;
}

// 1周期ぶんの記録。**TRAWを読むのはここだけ**（本番の3_探索は untilNear と watch で
// 1周期に2回読んでいて、条件が見た値とログに出た値が違う）
void record() {
  if (g_count >= kMaxSamples) {
    g_overflowed = true;
    return;
  }
  const int32_t us = robot().sonar.getRawUs();
  const double deg = robot().rotatedDeg - g_zeroDeg;
  g_spanSec = robot().stepSec;  // 最後に記録した時刻＝この区間にかかった時間
  const int reflection = robot().color.getReflection();

  Sample& s = g_samples[g_count++];
  s.deciDeg = static_cast<int16_t>(std::lround(deg * 10.0));
  s.trawUs = static_cast<int16_t>(us > 32767 ? 32767 : (us < -1 ? -1 : us));
  s.ref = static_cast<uint8_t>(reflection < 0 ? 0 : (reflection > 255 ? 255 : reflection));
}

// 有効なエコー（pbioエラーでもエコーなしでもない）か
bool hasEcho(const Sample& s, int32_t limitUs) {
  return s.trawUs > 0 && s.trawUs <= limitUs;
}

// しきい値ごとに「本番なら止まっていた角度」を出す。
// kHitsToTrigger 周期続けてエコーが見えた、最初の角度
void printTriggerAngles() {
  for (int i = 0; i < kLimitCount; ++i) {
    const int32_t limit = kLimits[i].us;
    int hits = 0;
    int firstDeci = 0;
    bool triggered = false;
    int echoes = 0;
    for (int n = 0; n < g_count; ++n) {
      const bool echo = hasEcho(g_samples[n], limit);
      if (echo) {
        ++echoes;
      }
      hits = echo ? hits + 1 : 0;
      if (!triggered && hits >= kHitsToTrigger) {
        triggered = true;
        firstDeci = g_samples[n].deciDeg;
      }
    }
    if (triggered) {
      robot().print("  %s(<=%dus): %d度で成立 / エコー%d回\n", kLimits[i].name,
                    static_cast<int>(limit), toDeg(firstDeci), echoes);
    } else {
      robot().print("  %s(<=%dus): 最後まで成立せず / エコー%d回\n", kLimits[i].name,
                    static_cast<int>(limit), echoes);
    }
  }
}

// いちばん近かったサンプル（凹みの底）と、その凹みの角度方向の中心。
// 最小値の角度は凹みの端に寄るので、ボトルの方向は中心のほうを見る
void printNearest() {
  int32_t minUs = -1;
  int minDeci = 0;
  for (int n = 0; n < g_count; ++n) {
    const Sample& s = g_samples[n];
    if (!hasEcho(s, UltrasonicSensor::kRawMaxUs)) {
      continue;
    }
    if (minUs < 0 || s.trawUs < minUs) {
      minUs = s.trawUs;
      minDeci = s.deciDeg;
    }
  }
  if (minUs < 0) {
    robot().print("  最短: エコーが1回も取れなかった\n");
    return;
  }
  robot().print("  最短: %d度 TRAW=%dus (%dmm相当)\n", toDeg(minDeci), static_cast<int>(minUs),
                toMm(minUs));

  // 凹みの底にいるサンプルを1度刻みのビンに立て、いちばん幅の広い連続区間の中点を採る
  const int32_t limit = minUs + kDentTolUs;
  constexpr int kBinMin = -180;
  constexpr int kBins = 361;
  bool marked[kBins] = {};
  for (int n = 0; n < g_count; ++n) {
    const Sample& s = g_samples[n];
    if (!hasEcho(s, limit)) {
      continue;
    }
    const int bin = toDeg(s.deciDeg) - kBinMin;
    if (bin >= 0 && bin < kBins) {
      marked[bin] = true;
    }
  }
  int bestStart = -1, bestEnd = -1, curStart = -1, curEnd = -1;
  for (int b = 0; b < kBins; ++b) {
    if (!marked[b]) {
      continue;
    }
    if (curStart < 0 || b - curEnd > kDentGapDeg) {
      curStart = b;
    }
    curEnd = b;
    if (bestStart < 0 || (curEnd - curStart) > (bestEnd - bestStart)) {
      bestStart = curStart;
      bestEnd = curEnd;
    }
  }
  if (bestStart < 0) {
    return;
  }
  robot().print("  凹みの中心: %d度（幅%d度）← ボトルの方向はこちら\n",
                (bestStart + bestEnd) / 2 + kBinMin, bestEnd - bestStart);
}

// 実際に回れたか。パワーが静止摩擦ぎりぎりだと、回り出さない／脈打って進む。
// （tools/sim の kSpinDeadband は実機で測った「その場旋回の動き出しに要るパワー」で、
//   いまの kScanPower と同じ25。つまり本番の探索は動き出しの境目そのもので回している）
void printSpin() {
  if (g_count == 0) {
    return;
  }
  const int spanMs = static_cast<int>(g_spanSec * 1000.0);
  const int msPerSample = g_count > 0 ? spanMs / g_count : 0;
  double maxAbsDeg = 0.0;
  int movedIndex = -1;
  for (int n = 0; n < g_count; ++n) {
    const double absDeg = std::abs(static_cast<double>(g_samples[n].deciDeg) / 10.0);
    if (absDeg > maxAbsDeg) {
      maxAbsDeg = absDeg;
    }
    if (movedIndex < 0 && absDeg >= 1.0) {
      movedIndex = n;
    }
  }
  const int turned = static_cast<int>(std::lround(maxAbsDeg));
  const int degPerSec = spanMs > 0 ? static_cast<int>(maxAbsDeg * 1000.0 / spanMs) : 0;
  robot().print("  旋回: %d度 / %dms（%d度/秒）\n", turned, spanMs, degPerSec);
  if (movedIndex < 0) {
    robot().print("  ※1度も回らなかった。旋回パワー不足（Sumo.cpp の kScanPower を上げる）\n");
  } else {
    robot().print("  動き出すまで: %dms\n", movedIndex * msPerSample);
  }
  if (maxAbsDeg < kProbeScanDeg - 5.0) {
    robot().print("  ※%d度まで回りきれていない。探索が途中で終わる原因になる\n",
                  static_cast<int>(kProbeScanDeg));
  }
}

// センサが実際に何msごとに値を更新しているか。
// 8ms周期より遅ければ同じ値が並ぶ（＝周期を速めても新しい情報は増えない）
void printUpdateRate() {
  int changes = 0;
  for (int n = 1; n < g_count; ++n) {
    if (g_samples[n].trawUs != g_samples[n - 1].trawUs) {
      ++changes;
    }
  }
  const int spanMs = static_cast<int>(g_spanSec * 1000.0);
  robot().print("  %dサンプル / %dms、値が変わったのは%d回", g_count, spanMs, changes);
  if (changes > 0) {
    robot().print("（実質%dmsごと）\n", spanMs / changes);
  } else {
    robot().print("（ずっと同じ値）\n");
  }
  if (g_overflowed) {
    robot().print("  ※記録バッファが溢れた（kMaxSamplesを増やす）\n");
  }
}

// 本番なら黒線で未発見として終わっていた角度（Sumo.cpp の touchedLine と同じ窓）
void printBlackLine() {
  for (int n = 0; n < g_count; ++n) {
    const double turned = std::abs(static_cast<double>(g_samples[n].deciDeg) / 10.0);
    if (turned < kIgnoreLineBelowDeg || turned > kProbeScanDeg - kLineMarginDeg) {
      continue;
    }
    if (g_samples[n].ref <= robot().targetBrightness) {
      robot().print("  黒線: %d度で踏んだ（本番はここで未発見として終わる）\n",
                    toDeg(g_samples[n].deciDeg));
      return;
    }
  }
  robot().print("  黒線: 踏まなかった\n");
}

// サンプルを1行ずつ出す（表計算に貼れるようタブ区切り）。1周期に kDumpLinesPerTick 行ずつ
void dumpSome() {
  for (int i = 0; i < kDumpLinesPerTick && g_dumpIndex < g_count; ++i, g_dumpIndex += kDumpEvery) {
    const Sample& s = g_samples[g_dumpIndex];
    robot().print("SAMP\t%d\t%d\t%d\t%d\t%d\n", g_dumpIndex, toDeg(s.deciDeg),
                  static_cast<int>(s.trawUs), toMm(s.trawUs), static_cast<int>(s.ref));
  }
}

}  // namespace

void makeSonarProbePlan(Plan& plan) {
  // 探索の向きは本番と同じ（Lコースなら左まわり、Rコースなら右まわり）
  const int spinPower = robot().leftCourse ? -kProbeSpinPower : kProbeSpinPower;

  // 1. TRAWモードへの切替にかかる時間を測る。
  //    本番は探索の1周期目でこれが起きるので、その周期だけ大きく遅れる
  plan.step("S1_TRAW切替")
      .stay()
      .onStart([] {
        const double t0 = robot().clock.now();
        const int32_t us = robot().sonar.getRawUs();
        g_primeMs = static_cast<int>((robot().clock.now() - t0) * 1000.0);
        robot().print("TRAWモード切替: %dms かかった（1回目の値 %dus）\n", g_primeMs,
                      static_cast<int>(us));
      })
      .untilSec(0.5);

  // 2. 止まったまま測る。ボトルを正面に置いておく。
  //    ここで値が暴れるなら、旋回のさせ方ではなくセンサの見え方の問題
  plan.step("S2_静止測定")
      .stay()
      .onStart([] {
        resetBuffer();
        g_zeroDeg = robot().rotatedDeg;
        robot().print("静止測定を%d秒（ボトルを正面に置いたまま動かさない）\n",
                      static_cast<int>(kStillSec));
      })
      .watch(record)
      .untilSec(kStillSec);

  plan.step("S3_静止の結果")
      .stay()
      .onStart([] {
        robot().print("── 静止の結果 ──\n");
        printUpdateRate();
        printTriggerAngles();
        printNearest();
      })
      .untilSec(1.0);

  // 3. 本番と同じ旋回。**エコーが出ても止まらず**最後まで回って記録する
  plan.step("S4_旋回スイープ")
      .onStart([] {
        resetBuffer();
        g_zeroDeg = robot().rotatedDeg;
        robot().print("旋回スイープ開始（%d度まで止まらずに記録する）\n",
                      static_cast<int>(kProbeScanDeg));
      })
      .spin(spinPower)
      .watch(record)
      .untilDeg(kProbeScanDeg)
      .untilSec(kSpinTimeoutSec);  // 回らなくても必ず終わる

  plan.step("S5_スイープの結果")
      .stay()
      .onStart([] {
        robot().print("── スイープの結果 ──\n");
        printSpin();
        printUpdateRate();
        printTriggerAngles();
        printNearest();
        printBlackLine();
      })
      .untilSec(1.0);

  // 4. 生データを全部出す。表計算に貼って角度と距離のグラフにする
  plan.step("S6_サンプル出力")
      .stay()
      .onStart([] {
        g_dumpIndex = 0;
        robot().print("SAMP\t番号\t角度\tTRAW_us\tmm相当\t反射光\n");
      })
      .watch(dumpSome)
      .until([] { return g_dumpIndex >= g_count; }, "出力おわり")
      .untilSec(60.0);

  // 5. 本番とまったく同じ .untilNear() を、逆まわりで実際に走らせる。
  //    3の記録から予想した角度と、実際に止まった角度が合うかを見る
  plan.step("S7_現行ロジック再現")
      .onStart([] {
        g_found = false;
        robot().print("逆まわりで untilNear() を実際に試す\n");
      })
      .spin(-spinPower)
      .untilNear(g_found)
      .untilDeg(kProbeScanDeg)
      .untilSec(kSpinTimeoutSec);

  plan.step("S8_再現の結果")
      .stay()
      .onStart([] {
        const double deg = robot().rotatedDeg - g_zeroDeg;
        const int32_t us = robot().sonar.getRawUs();
        robot().print("── 再現の結果 ──\n");
        robot().print("  %s / 止まった角度: %d度\n", g_found ? "検知した" : "検知しなかった",
                      static_cast<int>(std::lround(deg)));
        robot().print("  止まった位置のTRAW: %dus (%dmm相当)\n", static_cast<int>(us), toMm(us));
        robot().print("検証おわり\n");
      })
      .untilSec(1.0);
}

}  // namespace kait
