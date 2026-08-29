#pragma once
#include "StepOutcome.hpp"
#include "../Calculation/IStepObserver.hpp"
#include "../Driving/IDriving.hpp"
#include "../Judgement/IJudgement.hpp"
#include "../Context.hpp"

namespace kait {

// 走行/判定の分割単位を「1走行×1判定」から「1つの区間」に組み替えたもの。
//
//   Step = 走行1つ + Guard列（判定+終了理由、追加順が優先度） + Observer列（毎周期の観測）
//
// tick() は次の3段で固定する：
//   1. Observer を全部回す（観測は終了判定より必ず先。判定が最新の観測を見られるようにする）
//   2. Guard を追加順に評価。最初に成立したものを採用し、走行を止めて終了理由を返す
//   3. どれも成立しなければ走行を実行し、kStepRunning を返す
//
// 「いつ止めるか」を判定するのはここ（Step）で、「止め方」は IDriving::stop() が持つ。
// ヒープを使わないため、Guard・Observer は固定長配列で保持する。
class Step {
public:
    static constexpr int kMaxGuards = 4;
    static constexpr int kMaxObservers = 2;

    explicit Step(IDriving& driving);

    // 終了条件を追加する。追加順が評価の優先順位になる（先に追加したものが優先）。
    // outcome に kStepRunning は指定できない（「未終了」の予約値のため、渡しても無視される）。
    void addGuard(IJudgement& judgement, StepOutcome outcome);

    // 毎周期の観測を追加する。Guard の評価より必ず先に呼ばれる。
    void addObserver(IStepObserver& observer);

    // Step を開始する。走行と全 Guard・Observer をリセットする。
    // Scene が Step を切り替えるたびに必ず呼ぶこと（呼び忘れると前回の内部状態が残る）。
    void begin(RobotContext& ctx);

    // 1周期ぶん進める。終了理由（kStepRunning以外）が確定したら走行を止めて返す。
    StepOutcome tick(RobotContext& ctx);

private:
    IDriving& driving_;

    IJudgement* guardJudgements_[kMaxGuards];
    StepOutcome guardOutcomes_[kMaxGuards];
    int guardCount_;

    IStepObserver* observers_[kMaxObservers];
    int observerCount_;
};

}  // namespace kait
