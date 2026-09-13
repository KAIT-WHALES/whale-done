// 台本の書き方の見本。新しい難所を作るときはこのファイルをコピーする。
//
// 覚えることは2つだけ。
//   1. どう走るか   … straight / lineTrace / spin / turnTo / stay
//   2. いつ止まるか … until で始まるもの（何個でも書ける。書いた順が優先度）
//
// 書き方の一覧は src/Plan.hpp の先頭にある。
#include "Plans.hpp"

namespace kait {

void makeSamplePlan(Plan& plan) {
  // 300mm まっすぐ進む
  plan.step("1_前進")
      .straight(40)
      .untilMm(300.0);

  // その場で右に90度回る。回りすぎないよう、3秒たったらあきらめる保険もつける。
  // 終了条件は書いた順に見るので「回りきった」が先、「時間切れ」が後。
  plan.step("2_右に90度")
      .spin(25)
      .untilDeg(90.0)
      .untilSec(3.0);

  // 前（0度）に向き直る。向き直りは終了条件を書かなくても
  // 「その向きに着いたら止まる」が自動でつく。
  plan.step("3_前を向く")
      .turnTo(0);

  // 黒線をなぞって進み、黒線を見失うか5秒たったら終わる。
  // skipIf をつけると、条件が真のときだけこの区間を飛ばせる。
  plan.step("4_ライントレース")
      .skipIf([] { return !robot().leftCourse; })
      .lineTrace(40)
      .untilSec(5.0);

  // 止まったまま距離センサを見て、100mm より近くに何か来たら終わる。
  plan.step("5_近づくまで待つ")
      .stay()
      .untilNear(100.0)
      .untilSec(10.0);

  // 一覧にない終了条件は until([]{ ... }) に自分で書く（true を返したら次へ）。
  plan.step("6_少し戻る")
      .straight(-30)
      .until([] { return robot().stepMm >= 50.0; }, "50mm戻った");
}

void makeArmTestPlan(Plan& plan) {
  // アームを上げる
  plan.step("1_アーム上げ")
      .armTo(90.0);

  // アームを下げる
  plan.step("2_アーム下げ")
      .armTo(0.0);
}

}  // namespace kait
