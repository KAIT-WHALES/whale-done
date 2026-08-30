#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ActionSpec.hpp"
#include "../Control/IScene.hpp"

namespace kait {

class BottleSampler;

// ============================================================================
//  シナリオの書き方カタログ  ―― 新しくシーンを作るときに読むのはここだけ ――
// ============================================================================
//
// シナリオの compose() に、上から順に走らせたいシーンを1行ずつ書く。
//
//     s.scene("1_移動")     .lineTrace(40).untilDistanceMm(100);
//     s.scene("2_姿勢補正") .turnToDeg(0).power(25).toleranceDeg(9);
//     s.scene("3_押し出し") .straight(40).untilBlackLine();
//
// 単位はすべて「度(deg)」と「ミリメートル(mm)」。シナリオに rad は出てこない。
//
// ---- 走り方（1シーンに1つ） --------------------------------------------
//   .straight(power)          まっすぐ進む
//   .lineTrace(power)         黒線をなぞって進む
//   .spin(power)              その場で回る（+で右まわり / -で左まわり）
//   .turnToDeg(deg)           決めた向きに向き直る（0度＝前方）
//   .turnToward(sampler)      探索で記録した向きに向き直る
//   .stay()                   止まったまま（観測だけしたいとき）
//
// ---- 終了条件（何個でも書ける。書いた順が優先度になる） ------------------
//   .untilDistanceMm(mm)              その距離だけ進んだ
//   .untilRotationDeg(deg)            その角度だけ回った
//   .untilSec(sec)                    その秒数が過ぎた
//   .untilHeadingReached()            目標の向きに着いた
//   .untilBlackLine()                 黒線を見つけた
//   .untilNearerThanMm(sampler, mm)   ボトルがその距離まで近づいた
//   .untilBottleFound(sampler, hits)  ボトルを指定回数以上検知した
//   .orDistanceMm(mm)                 untilDistanceMm の別名（保険の条件だと読ませたいとき）
//
// ---- 調整・その他 --------------------------------------------------------
//   .power(p)                 パワーを後から指定する
//   .toleranceDeg(deg)        向き直りの許容誤差
//   .watch(observer)          毎周期の観測を足す
//   .use<SceneClass>(args...) 自作のシーンクラスを差し込む
//   .skipIf(条件)             条件が真ならこのシーンを飛ばす
//
// ---- クラスを書くべき境界線 ---------------------------------------------
//   1つのシーンの中で、条件によって「次にやること」が変わるときだけ
//   シーンクラスを書く（例：BottleSearchScene の 旋回⇄停止 の往復）。
//   それ以外は必ずここに1行で書く。
// ============================================================================
class SceneHandle {
public:
    explicit SceneHandle(const char* label);

    // ---- 走り方 ----
    SceneHandle& straight(int power);
    SceneHandle& lineTrace(int power);
    SceneHandle& spin(int power);
    SceneHandle& turnToDeg(double deg);
    SceneHandle& turnToward(const BottleSampler& sampler);
    SceneHandle& stay();

    // ---- 調整 ----
    SceneHandle& power(int p);
    SceneHandle& toleranceDeg(double deg);
    SceneHandle& watch(IStepObserver& observer);

    // ---- 終了条件 ----
    SceneHandle& untilDistanceMm(double mm);
    SceneHandle& untilRotationDeg(double deg);
    SceneHandle& untilSec(double sec);
    SceneHandle& untilHeadingReached();
    SceneHandle& untilBlackLine();
    SceneHandle& untilNearerThanMm(BottleSampler& sampler, int32_t mm);
    SceneHandle& untilBottleFound(BottleSampler& sampler, int hits);
    SceneHandle& orDistanceMm(double mm) { return untilDistanceMm(mm); }

    // ---- 自作のシーンクラスを差し込む ----
    template <class T, class... Args>
    SceneHandle& use(Args&&... args) {
        custom_ = std::make_unique<T>(std::forward<Args>(args)...);
        return *this;
    }

    // ---- 分岐 ----
    // 条件が真ならこのシーンには入らず、次のシーンへ進む。
    // 「どういうときに飛ばすか」がシーン一覧のその行に書いてあるので、
    // compose() を上から読むだけで実際に走る経路が分かる。
    SceneHandle& skipIf(std::function<bool(RobotContext&)> condition);

    // ---- ここから下はフレームワーク内部（初学者は読まなくてよい） ----
    std::unique_ptr<IScene> build();
    const std::string& label() const { return label_; }
    const std::function<bool(RobotContext&)>& skipCondition() const { return skipCondition_; }

private:
    SceneHandle& setDrive(DriveKind kind, int drivePower);
    SceneHandle& addUntil(UntilKind kind, double value, BottleSampler* sampler);
    void addObserver(IStepObserver& observer);

    std::string label_;
    ActionSpec spec_;
    std::unique_ptr<IScene> custom_;
    std::function<bool(RobotContext&)> skipCondition_;
};

// シーンの一覧。シナリオの compose() が受け取る。
class Script {
public:
    // シーンを1つ足して、その設定用ハンドルを返す。
    SceneHandle& scene(const char* label);

    void clear();

    // ---- フレームワーク内部 ----
    std::vector<std::unique_ptr<SceneHandle>>& entries() { return entries_; }

private:
    // 参照を返すため、要素のアドレスが動かない形で持つ。
    std::vector<std::unique_ptr<SceneHandle>> entries_;
};

}  // namespace kait
