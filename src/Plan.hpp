#pragma once

#include <cstddef>
#include <deque>
#include <functional>
#include <vector>

#include "Color.hpp"

namespace kait {

// ============================================================================
//  台本(Plan)の書き方  ―― 走らせ方を変えたいときに読むのはここだけ ――
// ============================================================================
//
// 走行は「区間(Step)」を上から順に実行するだけの仕組み。
// 1つの区間は【どう走るか】1つと【いつ止まるか】1つ以上でできている。
//
//     plan.step("1_移動")   .lineTrace(40).untilMm(100);
//     plan.step("2_姿勢補正").turnTo(0);
//     plan.step("3_押し出し").straight(40).untilBlackLine();
//
// 単位は「度(deg)」と「ミリメートル(mm)」と「秒」。ラジアンは出てこない。
//
// ---- どう走るか（1区間に1つ） ------------------------------------------
//   .straight(power)              まっすぐ進む（.straightByBoth と同じ。走り出しの向きを保つ）
//   .straightByEncoder(power)     左右のエンコーダが同じだけ回るように直しながら進む
//   .straightByGyro(power)        走り出しの向きをジャイロで保ちながら進む
//   .straightByGyro(power, deg)   決めた向き（turnToと同じ絶対角）を保ちながら進む
//   .straightByGyro(power, []{ ... })  向きが走る直前まで決まらないとき
//   .straightByBoth(power)        合わせわざ。エンコーダとジャイロの両方で向きを見ながら進む
//   .straightByBoth(power, deg)   同上。保つ向きを渡す（[]{ ... } でも渡せる）
//   .lineTrace(power)             黒線をなぞって進む（既定：右エッジ）
//   .lineTrace(power, Edge::Left) 黒線の反対側（左エッジ）をなぞって進む
//   .lineTrace(power, edge, kp, ki, kd)  PID（src/Moves.cppの既定値）をこの区間だけ変える
//                                        （きついカーブでpowerを下げるだけでは曲がりきれないときに使う）
//   .spin(power)          その場で回る（+で右まわり / -で左まわり）
//                         （回っている間に回転中心が前後へずれたぶんは自動で戻す。.turnTo も同じ）
//   .turnTo(deg)          決めた向きに向き直る（0度＝前方）
//   .turnTo([]{ ... })    向きが走る直前まで決まらないとき（探索の結果など）
//   .armTo(deg)           アームを指定角度まで動かす（走行はしない。電源投入時が0度）
//   .stay()               止まったまま
//   .move([]{ ... })      自作の走り方（毎周期呼ばれる。モータへ出力する）
//
// ---- いつ止まるか（何個でも書ける。書いた順が優先度） --------------------
//   .untilMm(mm)          その距離だけ進んだ
//   .untilDeg(deg)        その角度だけ回った
//   .untilSec(sec)        その秒数が過ぎた
//   .untilBlackLine()     黒線を見つけた（キャリブレーション済みの反射光で見る）
//   .untilBlackLine(mm)   同上。ただし走り出してその距離までは見ない（線の上から出るとき）
//   .untilColor(色)       指定した色を見つけた（カラーセンサのHSVで見る）
//                         色は Color::Black / White / Red / Yellow / Green / Blue
//   .untilColor({色, 色}, 変数)  並べたどれかの色を見つけた。見つけた色を変数に書く
//   .untilColorCount(色, 本数)   指定した色の線をその本数だけ横切った
//   .untilColorCount(色, []{ ... })  本数が走る直前まで決まらないとき
//   .untilPastColor(色)          指定した色の線を抜けた（その色を続けて見たあと、黒を続けて見た。
//                                黒がまとまって見えないときは、その色を見なくなって少し経ったら成立）
//   .untilPastColor(色, 本数)    その本数だけ抜けた。線の手前ではなく「抜けた先」で
//                                止めたいときに使う（マーカーの上をライントレースで
//                                走り切るので、線と機体が平行になった状態で終われる）
//   .untilPastColor(色, []{ ... })   本数が走る直前まで決まらないとき
//   .untilNear()          距離センサに何か見えた（存在判定。距離のmm値は見ない。角度が定まらない探索向き）
//   .untilNear(変数)      同上。見えたら変数を true にする（見えなければ false）
//   .untilClose(mm)       距離センサの実測距離がその距離以下になった（正面から近づく接近向き）
//   .untilArmStall()      アームが押し当たって止まった（目標角度に届かない押し当て向き）
//   .until([]{ ... })     自作の終了条件（trueを返したら次の区間へ）
//   ※ .turnTo() と .armTo() は「目標に着いたら止まる」が自動でつく。
//     .turnTo() には「5秒たっても着かなければあきらめる」保険も自動でつく。
//   ※ 区間が終わるとアームはその角度で保持される（次の区間で走っても下がらない）。
//
// ---- 同じ並びをくり返す --------------------------------------------------
//   同じ区間の並びを何周も走るとき、その回数ぶん並べ直さなくてよい。
//
//     const std::size_t しるし = plan.mark();   ← ここから
//     plan.step("1_向き").turnTo(...);
//     plan.step("2_直進").straight(40).untilMm(500);
//     plan.repeatFrom(しるし, 3);               ← ここまでを合計3回走る
//
//   区間の数はそのまま実機のヒープに効く（doc/design/memory.md）ので、周回ぶんを
//   並べて展開すると足りなくなる。くり返しなら1周ぶんの区間で済む。
//   ※ 戻るのは「最後の区間を走り切ったとき」だけ。.skipIf() で飛ばされて終わりまで
//     来たときは戻らないので、期限切れのときはくり返しから抜けられる。
//   ※ くり返す区間は2周目も同じ実体を使う。区間をまたいで覚えておきたい値は
//     .onStart() で毎回入れ直すこと（src/Moves.cpp の走り方はそうなっている）。
//
// ---- そのほか -----------------------------------------------------------
//   .onStart([]{ ... })   区間の開始時に1回だけ実行する
//   .watch([]{ ... })     毎周期実行する（センサの記録など）
//   .skipIf([]{ ... })    条件が真なら、この区間を飛ばす
//   .keepMoving()         区間終了時に停止せず、次の走行区間へ連続する
//                         （次の区間も走行動作を持つ場合だけ使う）
//
// ---- 走行体を触る -------------------------------------------------------
//   自作の走り方・終了条件の中では robot() で走行体に触る。
//     robot().stepMm / stepDeg / stepSec   この区間が始まってからの進み具合
//     robot().forwardMm                    起動からの前後の移動量（前が+。バックすると減る）
//     robot().headingDeg                   いまの向き（前が0度、左まわりで増える）
//     robot().sonar.getRawDistance()       距離センサ [mm]（取れないと-1。getDistance と混ぜない）
//     robot().color.getReflection()        カラーセンサの反射光
//     robot().onBlackLine()                いま黒線の上にいるか
//     robot().courseSign()                 Lコース=-1 / Rコース=+1（向きに掛けて両コースに対応する）
//     robot().motor.setPower(right, left)  モータへ出力する
//   一覧は src/Robot.hpp にある。
//
// ---- 区間の中で「次にやること」が変わるとき ------------------------------
//   まず、1区間に .until...() を並べるだけで済まないか疑う（止まらず続けながら
//   監視するだけなら足りる。手本は src/Plans/Sumo.cpp の 3_探索）。
//   質の違う動きを交互に繰り返す必要があるときだけ、区間を分けて並べ、
//   見つかったら .skipIf() で残りを飛ばす（台本の中でクラスは作らない。
//   区間をまたぐ値は台本ファイルの変数に置く）。
//   それでも書けないときは src/Moves.cpp に Step のメソッドを1つ足す。
// ============================================================================

using Move = std::function<void()>;   // 毎周期呼ばれる。モータへ出力する
using Until = std::function<bool()>;  // trueを返したら次の区間へ進む

// std::function がラムダの捕獲を自分の中に収める上限。libstdc++ はこれを
// 「void* ／ 関数ポインタ ／ メンバ関数ポインタ の union」の大きさと境界で決めている
// （<bits/std_function.h> の _Nocopy_types と __stored_locally）。収まらない捕獲は、
// そのぶんヒープのかたまりを1つ取る。実機のヒープは32KBしかない。
//
//   実機(32ビットARM)  8バイト・4バイト境界 … double(8バイト境界)は収まらない
//   PC(x86-64)        16バイト・8バイト境界 … double も収まる
//
// つまり「PCでは確保が起きないのに実機では起きる」捕獲がある。make test の見積りは
// PCで測るので、そのぶん実機を少なめに見積もる（doc/design/memory.md）。
namespace CaptureLimit {
struct Probe;
union Nocopy {
  void* object;
  void (*functionPointer)();
  void (Probe::*memberPointer)();
};
constexpr std::size_t kMaxSize = sizeof(Nocopy);
constexpr std::size_t kMaxAlign = alignof(Nocopy);
#ifdef SPIKERT
static_assert(kMaxSize == 8 && kMaxAlign == 4,
              "実機の捕獲上限が想定と違う。doc/design/memory.md と下の注意書きを直すこと");
static_assert(kMaxAlign < alignof(double), "double が収まるなら float へ寄せる必要はない");
#endif
}  // namespace CaptureLimit

// ラインのどちら側をなぞるか（センサーからみてラインがある側）。
// 実機で曲がる向きが逆だったら、src/Moves.cpp の lineTrace() の符号を入れ替える。
enum class Edge { Right, Left };

class Step {
 public:
  // name は区間より長生きするもの（台本に直に書いた文字列）を渡すこと。実体はここでは
  // 持たない。std::string にすると区間ごとにヒープを食う（Condition::reason と同じ決まり。
  // 実機のヒープは32KBしかない。doc/design/memory.md）。名前を実行時に組み立てる台本は、
  // 置き場を自分で用意する（手本は src/Plans/Rally.cpp の gStepNames）。
  explicit Step(const char* name) : name_(name) {}
  ~Step();

  // 覚え書き（newState）の実体を持つので、区間は複製しない。
  // 台本からは Plan::step() が返す参照だけを触る。
  Step(const Step&) = delete;
  Step& operator=(const Step&) = delete;

  // ── どう走るか（中身は src/Moves.cpp） ──
  Step& straight(int power);           // まっすぐ進む（中身は .straightByBoth）
  Step& straightByEncoder(int power);  // 左右のエンコーダをそろえて進む
  Step& straightByGyro(int power);     // 走り出しの向きを保って進む
  Step& straightByGyro(int power, double deg);                 // 決めた向きを保って進む
  Step& straightByGyro(int power, std::function<double()> deg);  // 向きが走る直前まで決まらないとき
  Step& straightByBoth(int power);     // 両方で向きを見て進む（合わせわざ）
  Step& straightByBoth(int power, double deg);
  Step& straightByBoth(int power, std::function<double()> deg);
  Step& lineTrace(int power, Edge edge = Edge::Right);
  Step& lineTrace(int power, Edge edge, double kp, double ki, double kd);  // PIDをその区間だけ変える
  Step& spin(int power);
  Step& turnTo(double deg, int power = 35, double toleranceDeg = 9.0);
  Step& turnTo(std::function<double()> deg, int power = 35, double toleranceDeg = 9.0);
  Step& armTo(double deg, int power = 25, double toleranceDeg = 5.0);
  Step& stay();
  Step& move(Move how);

  // ── いつ止まるか ──
  Step& untilMm(double mm);
  Step& untilDeg(double deg);
  Step& untilSec(double sec);
  Step& untilBlackLine(double afterMm = 0.0);
  Step& untilColor(Color color);
  Step& untilColor(std::vector<Color> colors, Color& found);
  Step& untilColorCount(Color color, int count);
  Step& untilColorCount(Color color, std::function<int()> count);
  Step& untilPastColor(Color color, int count = 1);
  Step& untilPastColor(Color color, std::function<int()> count);
  Step& untilNear();
  Step& untilNear(bool& found);
  Step& untilClose(double mm);
  Step& untilArmStall();
  Step& until(Until condition, const char* reason = "自作の条件");

  // ── そのほか ──
  Step& onStart(std::function<void()> action);
  Step& watch(std::function<void()> action);
  Step& skipIf(Until condition);
  Step& keepMoving();  // 区間終了時にモータを止めず、次の区間へ進む

  // ── ここから下は実行の仕組み（台本を書くだけなら読まなくてよい） ──

  // 区間ごとの覚え書き（src/Moves.cpp の State）を1つ確保して、生ポインタを返す。
  // 実体はこの区間が持ち、区間が消えるときにまとめて解放する。
  //
  // 走り方・終了条件のラムダは、この生ポインタ「だけ」を捕まえること。ほかに渡したい値
  // （power や許容角など）は State の中に入れる。捕獲が std::function に収まらないと、
  // そのぶんヒープのかたまりが1つ増える（上の CaptureLimit を見よ）。
  //   ・shared_ptr … 単純にコピーできないので必ず外れる
  //   ・double     … 実機では8バイト境界が要るので外れる（しきい値は float で持つ）
  //   ・生ポインタ … 4バイト・単純コピー可。収まる
  // 実機のヒープは32KBしかない（doc/design/memory.md）。
  template <typename T>
  T* newState() {
    struct Box : StateBox {
      T value;
    };
    Box* box = new Box {};
    box->next = states_;
    box->destroy = [](StateBox* p) { delete static_cast<Box*>(p); };
    states_ = box;
    return &box->value;
  }

  const char* name() const { return name_; }
  bool hasCondition() const {
    // .watch() も条件の列に入っているので、本物の終了条件（reasonがある）だけ数える
    for (const Condition& condition : conditions_) {
      if (condition.reason != nullptr) {
        return true;
      }
    }
    return false;
  }
  bool shouldSkip() const { return skip_ && skip_(); }
  bool stopAtEnd() const { return stopAtEnd_; }
  void begin();
  // 1周期ぶん実行する。終わったなら、その理由を返す（続くなら nullptr）。
  const char* run();

 private:
  // reason は台本の中に書いた文字列（const char*）をそのまま指す。std::string で
  // 持つと区間ごとにヒープを食う（実機のヒープは32KBしかない。doc/design/memory.md）。
  // reason が nullptr のものは .watch()（けっして成立しない＝観測するだけ）。
  // 観測のために入れ物をもう1つ持つより、この列に相乗りするほうが実機のヒープに優しい。
  struct Condition {
    Until check;
    const char* reason;
  };

  void reserveConditions();

  // newState() が確保した覚え書きを数珠つなぎにしておく頭。区間ごとに1本だけ持てば
  // よいので、個数ぶんの入れ物（vector）は要らない。
  struct StateBox {
    StateBox* next;
    void (*destroy)(StateBox*);
  };

  const char* name_;
  Move move_;
  std::vector<Condition> conditions_;
  std::function<void()> onStart_;
  Until skip_;
  StateBox* states_ {nullptr};
  bool stopAtEnd_ {true};
};

// 区間を並べたもの。難所ひとつぶんの攻略手順にあたる。
class Plan {
 public:
  // 区間を1つ足して、その設定用の参照を返す。
  Step& step(const char* name);

  // いまの位置に印をつけて返す（くり返しの「ここから」）。
  std::size_t mark() const { return steps_.size(); }
  // 印から後ろに並べた区間を、合計 times 回走る。1以下なら何もしない。
  void repeatFrom(std::size_t mark, int times);

  void tick();  // 周期タスクから毎回呼ぶ
  bool finished() const { return index_ >= steps_.size(); }
  void clear();

 private:
  // くり返し。end まで走り切ったら begin へ戻る、を remaining 回だけ。
  struct Repeat {
    std::size_t begin;
    std::size_t end;
    int remaining;
  };

  // step() が返す参照が後から無効にならないよう、要素が動かない deque で持つ。
  std::deque<Step> steps_;
  std::vector<Repeat> repeats_;
  std::size_t index_ {0};
  bool started_ {false};
};

}  // namespace kait
