# 判定クラス再設計プラン（Judgement Refactor Plan）

統合版 v3 — 判定・計測・計算の分離 ＋ 絶対2回探索 ＋ ボトル座標計算クラス

---

## 背景・動機

`src/Judgement/IJudgement.hpp` は `bool judge(RobotContext&)` と `void reset()` のみの最小抽象として定義されているが、利用箇所を見ると **抽象の旨味がほぼ失われている** 状態。さらに、ボトル探索では **複数検知の累積とボトル座標計算** を 1 シーンにベタ書きしており、責務が分離されていない。

### 現状の Judgement 一覧

| クラス | ファイル | 役割 | 動的 setter |
|---|---|---|---|
| `IJudgement` | `src/Judgement/IJudgement.hpp` | 抽象基底（`bool judge()` / `void reset()`） | — |
| `DistanceJudgement` | `src/Judgement/DistanceJudgement.{hpp,cpp}` | エンコーダ積算距離が目標到達 | `setTargetDistance` |
| `AngleJudgement` | `src/Judgement/AngleJudgement.{hpp,cpp}` | heading 相対回転量が目標到達 | `setTargetAngle` |
| `HeadingJudgement` | `src/Judgement/HeadingJudgement.{hpp,cpp}` | heading 絶対角度が許容誤差内 | `setTargetHeading` |
| `LineJudgement` | `src/Judgement/LineJudgement.{hpp,cpp}` | 反射光が閾値以下 | なし |
| `SonarJudgement` | `src/Judgement/SonarJudgement.{hpp,cpp}` | ソナー距離が閾値以下 | なし |

### 抽象が漏れている利用箇所

| 場所 | 漏れている内容 |
|---|---|
| `src/Scene/BottleSearchScene.cpp:119-131` | `lineAbortArmed_` フラグ＋ armed 後の AND 合成 |
| `src/Scene/BottleSearchScene.cpp:140-147` | `SonarJudgement` 成立後の距離再取得（判定と取得が分離） |
| `src/Scene/BottleApproachScene.cpp:55-95` | heading→distance 直列を `State` 機械で表現 |
| `src/Scene/BottleApproachScene.hpp:55,57` | `HeadingJudgement&` / `DistanceJudgement&` を **具象保持** |
| `src/Scene/DrivingStep.hpp:20-25` | `setHeadingTarget()` が `HeadingJudgement&` を引数要求 |
| `src/Scenario/SumoScenario.cpp:48-77` | `std::make_unique<HeadingJudgement>` 等で具象生成 |

### 解決したい本質的問題

1. **`judge()` の戻り値が `bool` しかなく、成立時の付随情報が失われる**
2. **判定の合成（AND/OR/Sequence/armed-after-AND）が呼び出し側（Scene）に漏れている**
3. **シーケンシャルな判定の直列化が `State` 機械として Scene に漏れている**
4. **具象 Judgement を直接保持／参照する箇所が多数あり、抽象を通せない**
5. **ボトル探索が 1 検知で即終了し、複数回観測による誤検知リスク低減ができていない**
6. **超音波センサーの読み取りと座標計算が `BottleSearchScene::recordDetection` にベタ書き**
7. **`SonarJudgement` が超音波センサーに直接アクセスしており、センサー集約の原則に反する**

---

## 確定した設計方針（v3）

### D-0. 責務分離の原則

**「センサー取得」「判定」「計算」「採用可否」を 4 層に分離する。**

```text
超音波センサー取得
  → BottlePositionCalculator（唯一のアクセス箇所）

検知閾値判定
  → BottleDetectionJudgement : IJudgement

計測結果の保存・平均・座標計算
  → BottlePositionCalculator

最終的な found 判定
  → BottlePositionCalculator::finalize()
     （将来的には IBottleAcceptancePolicy に分離可能）

黒線判定
  → LineJudgement : IJudgement

2回探索の制御
  → 2つの BottleSearchScene（SumoScenario が登録）
```

**重要: `BottlePositionCalculator` は `IJudgement` を継承しない。**

判定とは「取得済みの値をどう解釈するか」であり、センサーを読む責務ではない。`SonarJudgement` がセンサーを読んでいたことが問題であり、`SonarJudgement` は **廃止** し `BottleDetectionJudgement` に置き換える。

### D-1. 探索フロー（絶対2回探索）

```
[1探索目] BottleSearchScene (isFinalAttempt = false)
  onEnter → スキップ判定なし（detection_.found を見ない）→ 手順2の姿勢へ
  tickScanning → 毎 tick calculator_.measure(ctx)
                  → 黒線検知（チャタリング対策あり）で探索終了
                  → BottleDetectionJudgement 成立 → saveLatestMeasurement()（探索継続）
  onExit  → finalize() は呼ばない（観測は保持される）

[2探索目] BottleSearchScene (isFinalAttempt = true)
  onEnter → 1回目の観測を消さない（calculator_.reset() を呼ばない）→ 探索開始
  tickScanning → 同上
  onExit  → calculator_.finalize() を呼ぶ

[BottleDetection]
  found = 2回目の探索完了時点で observationCount() >= 1

[SumoScenario]
  BottleSearchScene 1 回目 → 2 回目
  ForkScanScene         → BottleDetection.found == false なら実行、true なら skip
  BottleApproachScene   → BottleDetection.found == true で動作
```

### D-2. 黒線検知（探索終了条件）とチャタリング対策

**黒線を検知したら探索は終了する。**

ただし、チャタリング防止のため、**最大旋回角（180°程度）に達していれば黒線検知はスルー**する。

```text
最低旋回角未満の黒線検知
  → 無視（既存 lineAbortArmed_ のまま）

最低旋回角以上、最大旋回角付近ではない黒線検知
  → 探索終了

最大旋回角付近の黒線検知
  → チャタリング対策で無視し、最大旋回角処理へ

最大旋回角到達
  → 探索終了
```

```cpp
const bool nearMaxAngle =
    completedScanAngleRad_ >=
    config_.maxScanAngleRad - config_.lineIgnoreMarginRad;

if (lineAbortArmed_ && onLine && !nearMaxAngle) {
    finishSearch(ctx, "黒線検知");
    return SceneStatus::Done;
}
```

`lineIgnoreMarginRad` は設定値（Config）として追加する。具体値は要確認（要確認事項 U-19）。

### D-3. 検知の扱い

- **1回の検知で探索を終了しない**（Recovering へ遷移しない、Done を返さない）
- 検知 → `saveLatestMeasurement()` → **探索を継続**（旋回・停止を続行）
- **2回目の探索後に 1 回でも検知していれば found = true**
- **観測数の上限は設けない**（`std::vector` で動的追加、無制限）

### D-4. 座標計算ロジック（座標平均）

各観測 i について：
```
bottleX_i = robotX_i + d_i * cos(heading_i)
bottleY_i = robotY_i + d_i * sin(heading_i)
```
その後、全観測の平均：
```
bottleOdomX = mean(bottleX_i)
bottleOdomY = mean(bottleY_i)
```
角度平均は単位ベクトル和：
```
headingAvg = atan2(mean(sin(heading_i)), mean(cos(heading_i)))
```

### D-5. Judgement 抽象プラン

- プラン A（戻り値 enum 化）は **不採用**。`bool judge()` のまま維持（本件の本質は bool→enum ではない）
- プラン B（合成 Judgement 導入）は将来保留
- プラン C（tickable 化）は範囲外
- 多態性は「センサー取得クラス」ではなく「判定方針」に使う

### D-6. 責務分担表

| クラス | 責務 | 触ってよいもの |
|---|---|---|
| `BottlePositionCalculator`（新） | 超音波センサー読み取り（`measure()`）、最新計測値保持、検知結果保存（`saveLatestMeasurement()`）、平均計算、ボトル座標計算、最終確定（`finalize()`） | **`ctx.device.ultrasonicSensor` 唯一**、`ctx.odometry`、`BottleDetection` |
| `BottleDetectionJudgement`（新） | `IBottleObservationSource::latestObservation()` を見て閾値判定。シーケンス番号で同一観測の再判定を防止 | `IBottleObservationSource` のみ |
| `BottleSearchScene`（改修） | 探索制御、毎 tick `measure()` → `judge()` → `saveLatestMeasurement()`、黒線終了判定、`isFinalAttempt` で `finalize()` | `BottlePositionCalculator` 参照、`IJudgement`、`IDriving` |
| `BottleDetection`（改修） | 検知結果のスナップショット。メソッド経由でのみ更新（`setEstimate()` / `setFound()` / `markHandled()`） | なし（他クラスからメソッド経由で編集） |
| `ForkScanScene`（既存） | `BottleDetection.found() == false` のとき走査本体実行 → `markHandled()` | `BottleDetection` |
| `BottleApproachScene`（既存） | `BottleDetection.found() == true` のとき接近 | `BottleDetection` |
| `IBottleAcceptancePolicy`（将来） | 最終採用可否の多態化（現在は `AtLeastOneMeasurementPolicy` 相当を `finalize()` 内に持つ） | `BottlePositionCalculator` |

---

## ファイル変更一覧

### 廃止
| ファイル | 内容 |
|---|---|
| `src/Judgement/SonarJudgement.{hpp,cpp}` | **廃止**。`BottleDetectionJudgement` に置き換え |

### 新規
| ファイル | 内容 |
|---|---|
| `src/Scene/BottlePositionCalculator.hpp` | クラス宣言（`IBottleObservationSource` 実装） |
| `src/Scene/BottlePositionCalculator.cpp` | 実装 |
| `src/Judgement/BottleDetectionJudgement.hpp` | クラス宣言（`IJudgement` 実装） |
| `src/Judgement/BottleDetectionJudgement.cpp` | 実装 |

### 変更
| ファイル | 変更内容 |
|---|---|
| `src/Scene/BottleDetection.hpp` | struct → class 化。メソッド経由でのみ更新（`setEstimate()` / `setFound()` / `markHandled()` / getter / `reset()`） |
| `src/Scene/BottleSearchScene.{hpp,cpp}` | `SonarJudgement` → `BottleDetectionJudgement`。`isFinalAttempt` フラグ追加。`recordDetection()` 廃止。毎 tick `measure()` → `judge()` → `saveLatestMeasurement()`。黒線終了に `lineIgnoreMarginRad` を追加 |
| `src/Scenario/SumoScenario.{hpp,cpp}` | `BottlePositionCalculator` 所有。`BottleSearchScene` に `isFinalAttempt` を渡す。`BottleSearchSceneConfig` に `lineIgnoreMarginRad` 追加 |
| `src/Scene/DrivingStep.hpp` | `setHeadingTarget` 廃止（具象依存解消は将来） |
| `src/Scene/BottleApproachScene.{hpp,cpp}` | `BottleDetection` の API 変更対応（メソッド経由） |

---

## キーコード

### BottleObservation / IBottleObservationSource

```cpp
// BottleObservation.hpp
#pragma once
#include <cstdint>

namespace kait {

// 1 回分の計測結果。
// valid == false の観測も最新値として保持し、
// 前回の有効な観測結果を誤って再利用しない。
struct BottleObservation {
    uint64_t sequence {0};
    bool valid {false};

    int32_t distanceMm {-1};
    double headingRad {0.0};
    double robotX {0.0};
    double robotY {0.0};
};

// 最新の計測結果を提供するソースの抽象。
// BottleDetectionJudgement はこのインターフェースだけを参照する。
class IBottleObservationSource {
public:
    virtual ~IBottleObservationSource() = default;
    virtual const BottleObservation& latestObservation() const = 0;
};

}  // namespace kait
```

### BottlePositionCalculator

```cpp
// BottlePositionCalculator.hpp
#pragma once
#include "../Context.hpp"
#include "BottleObservation.hpp"
#include "BottleDetection.hpp"
#include <cstdint>
#include <vector>

namespace kait {

// 超音波センサーに唯一アクセスするクラス。
// IJudgement を継承しない（センサー取得と判定は分離する）。
class BottlePositionCalculator : public IBottleObservationSource {
public:
    explicit BottlePositionCalculator(BottleDetection& detection);

    // 超音波センサーを読み、最新値だけ更新する（唯一のセンサーアクセス箇所）。
    void measure(RobotContext& ctx);

    // 判定成立後、最新計測値を観測結果として保存する。
    // 保存時に平均・座標を再計算し、BottleDetection へ途中経過を反映する。
    void saveLatestMeasurement();

    const BottleObservation& latestObservation() const override;

    size_t observationCount() const;

    double averageDistanceMm() const;
    double averageHeadingRad() const;

    void bottlePosition(double& outX, double& outY) const;

    // 2回目の探索完了後に最終確定する。
    // observationCount() >= 1 なら found = true、0 なら false。
    void finalize();

    // 全観測をクリアし、BottleDetection を初期状態に戻す。
    // SumoScenario::onEnter でのみ呼ぶ（各探索シーンの onEnter では呼ばない）。
    void reset();

private:
    std::vector<BottleObservation> observations_;
    BottleObservation latest_;
    BottleDetection& detection_;

    // observations_ の内容から平均を計算し、detection_ に途中経過を書き戻す
    void updateDetectionEstimate();
};

}  // namespace kait
```

```cpp
// BottlePositionCalculator.cpp
#include "BottlePositionCalculator.hpp"
#include <cmath>

namespace kait {

BottlePositionCalculator::BottlePositionCalculator(BottleDetection& detection)
    : detection_(detection) {}

void BottlePositionCalculator::measure(RobotContext& ctx) {
    ++latest_.sequence;
    latest_.distanceMm = ctx.device.ultrasonicSensor.getDistance();

    const auto& pos = ctx.odometry.getPosition();
    latest_.headingRad = pos.heading;
    latest_.robotX = pos.x;
    latest_.robotY = pos.y;

    latest_.valid = latest_.distanceMm > 0;
}

void BottlePositionCalculator::saveLatestMeasurement() {
    if (!latest_.valid) {
        return;
    }
    observations_.push_back(latest_);
    updateDetectionEstimate();
}

const BottleObservation& BottlePositionCalculator::latestObservation() const {
    return latest_;
}

size_t BottlePositionCalculator::observationCount() const {
    return observations_.size();
}

double BottlePositionCalculator::averageDistanceMm() const {
    if (observations_.empty()) return -1.0;
    double sum = 0.0;
    for (const auto& o : observations_) {
        sum += static_cast<double>(o.distanceMm);
    }
    return sum / static_cast<double>(observations_.size());
}

double BottlePositionCalculator::averageHeadingRad() const {
    if (observations_.empty()) return 0.0;
    double sumCos = 0.0, sumSin = 0.0;
    for (const auto& o : observations_) {
        sumCos += std::cos(o.headingRad);
        sumSin += std::sin(o.headingRad);
    }
    return std::atan2(sumSin, sumCos);
}

void BottlePositionCalculator::bottlePosition(double& outX, double& outY) const {
    outX = 0.0; outY = 0.0;
    if (observations_.empty()) return;

    double sumX = 0.0, sumY = 0.0;
    for (const auto& o : observations_) {
        // 各観測のボトル絶対座標を先に計算 → 平均（座標平均）
        sumX += o.robotX + static_cast<double>(o.distanceMm) * std::cos(o.headingRad);
        sumY += o.robotY + static_cast<double>(o.distanceMm) * std::sin(o.headingRad);
    }
    const double n = static_cast<double>(observations_.size());
    outX = sumX / n;
    outY = sumY / n;
}

void BottlePositionCalculator::finalize() {
    const bool found = !observations_.empty();
    double bx = 0.0, by = 0.0;
    bottlePosition(bx, by);

    detection_.setEstimate(
        observationCount(),
        averageDistanceMm(),
        averageHeadingRad(),
        bx,
        by);
    detection_.setFound(found);
}

void BottlePositionCalculator::reset() {
    observations_.clear();
    latest_ = BottleObservation{};
    detection_.reset();
}

void BottlePositionCalculator::updateDetectionEstimate() {
    double bx = 0.0, by = 0.0;
    bottlePosition(bx, by);
    detection_.setEstimate(
        observationCount(),
        averageDistanceMm(),
        averageHeadingRad(),
        bx,
        by);
}

}  // namespace kait
```

### BottleDetectionJudgement

```cpp
// BottleDetectionJudgement.hpp
#pragma once
#include "IJudgement.hpp"
#include "../Scene/BottleObservation.hpp"

namespace kait {

// 最新の計測結果が閾値以内かを判定する IJudgement 実装。
// 超音波センサーには直接アクセスせず、IBottleObservationSource のみを参照する。
// シーケンス番号で「同一計測結果の再判定」を防止する。
class BottleDetectionJudgement : public IJudgement {
public:
    BottleDetectionJudgement(const IBottleObservationSource& source,
                             int32_t thresholdMm);
    bool judge(RobotContext& ctx) override;
    void reset() override;

private:
    const IBottleObservationSource& source_;
    int32_t thresholdMm_;
    uint64_t consumedSequence_ {0};
};

}  // namespace kait
```

```cpp
// BottleDetectionJudgement.cpp
#include "BottleDetectionJudgement.hpp"

namespace kait {

BottleDetectionJudgement::BottleDetectionJudgement(
    const IBottleObservationSource& source, int32_t thresholdMm)
    : source_(source), thresholdMm_(thresholdMm) {}

bool BottleDetectionJudgement::judge(RobotContext&) {
    const auto& observation = source_.latestObservation();

    // 同じ計測結果を複数回検知した扱いにしない
    if (observation.sequence == consumedSequence_) {
        return false;
    }
    consumedSequence_ = observation.sequence;

    return observation.valid &&
           observation.distanceMm > 0 &&
           observation.distanceMm <= thresholdMm_;
}

void BottleDetectionJudgement::reset() {
    consumedSequence_ = 0;
}

}  // namespace kait
```

### BottleDetection（struct → class 化）

```cpp
// BottleDetection.hpp
#pragma once
#include <cstddef>
#include <cstdint>

namespace kait {

// ボトル探索シーンと接近シーンの間で共有する検知結果。
// SumoScenarioが所有し、各シーンへ参照で渡す。
// 公開フィールドは持たず、メソッド経由でのみ更新する。
class BottleDetection {
public:
    void reset();

    // 計測結果の途中経過／最終結果を保存する（BottlePositionCalculator が呼ぶ）
    void setEstimate(size_t observationCount,
                     double averageDistanceMm,
                     double averageHeadingRad,
                     double bottleOdomX,
                     double bottleOdomY);

    // 最終的な検知確定（2回目の探索完了後に finalize() が呼ぶ）
    void setFound(bool found);

    // フォーク走査シーンが処理を引き受けたことを記録する
    void markHandled();

    bool found() const { return found_; }
    bool handled() const { return handled_; }

    size_t observationCount() const { return observationCount_; }
    double averageDistanceMm() const { return averageDistanceMm_; }
    double averageHeadingRad() const { return averageHeadingRad_; }
    double bottleOdomX() const { return bottleOdomX_; }
    double bottleOdomY() const { return bottleOdomY_; }

private:
    bool found_ {false};
    bool handled_ {false};

    size_t observationCount_ {0};
    double averageDistanceMm_ {0.0};
    double averageHeadingRad_ {0.0};
    double bottleOdomX_ {0.0};
    double bottleOdomY_ {0.0};
};

}  // namespace kait
```

### BottleSearchScene（改修後）

```cpp
// BottleSearchScene.hpp
#pragma once

#include "../Control/IScene.hpp"
#include "../Judgement/AngleJudgement.hpp"
#include "../Judgement/HeadingJudgement.hpp"
#include "../Judgement/LineJudgement.hpp"
#include "../Judgement/BottleDetectionJudgement.hpp"
#include "../Driving/TurnDriving.hpp"
#include "../Driving/TurnToHeadingDriving.hpp"
#include "BottleDetection.hpp"
#include "BottlePositionCalculator.hpp"
#include <cstdint>
#include <memory>

namespace kait {

struct BottleSearchSceneConfig {
    double maxScanAngleRad;
    double scanStepAngleRad;
    double scanPauseSec;
    int32_t bottleDetectionThresholdMm;
    int turnPower;
    double headingToleranceRad;
    double lineIgnoreMarginRad;   // 最大旋回角付近の黒線検知を無視する余裕角度（チャタリング対策）
};

// ボトル探索シーン（ET相撲 手順3/4）。
// SumoScenario が 2 インスタンス登録し、1回目と2回目を実行する。
// 2回目のインスタンス（isFinalAttempt = true）の onExit で finalize() を呼ぶ。
class BottleSearchScene : public IScene {
public:
    BottleSearchScene(BottlePositionCalculator& calculator,
                      const BottleSearchSceneConfig& config,
                      bool isFinalAttempt,
                      const char* label = "BottleSearchScene");

    void onEnter(RobotContext& ctx) override;
    SceneStatus tick(RobotContext& ctx) override;
    void onExit(RobotContext& ctx) override;
    void reset() override;

private:
    enum class State { Aligning, Scanning, Recovering };
    enum class ScanPhase { Turning, Pausing };

    SceneStatus tickAligning(RobotContext& ctx);
    SceneStatus tickScanning(RobotContext& ctx);
    SceneStatus tickRecovering(RobotContext& ctx);
    SceneStatus runScanStep(RobotContext& ctx);
    void beginScanning(RobotContext& ctx);
    void beginNextScanSegment();
    void beginHeadingAlign(RobotContext& ctx, const char* reason);
    bool shouldAbortByLine(RobotContext& ctx);
    void finishSearch(RobotContext& ctx, const char* reason);

    BottlePositionCalculator& calculator_;
    const char* label_;
    BottleSearchSceneConfig config_;
    bool isFinalAttempt_;

    TurnDriving scanDriving_;
    TurnToHeadingDriving recoveryDriving_;
    AngleJudgement segmentAngleJudgement_;
    AngleJudgement lineAbortArmJudgement_;   // 開始ラインを外すまでの最低旋回角
    HeadingJudgement recoveryJudgement_;

    std::unique_ptr<IJudgement> lineJudgement_;
    std::unique_ptr<IJudgement> bottleJudgement_;  // BottleDetectionJudgement

    double completedScanAngleRad_;
    double currentSegmentAngleRad_;
    double pauseStartSec_;
    bool lineAbortArmed_;
    State state_;
    ScanPhase scanPhase_;
};

}  // namespace kait
```

```cpp
// BottleSearchScene.cpp（骨子のみ）
SceneStatus BottleSearchScene::tickScanning(RobotContext& ctx) {
    // 毎 tick センサー計測 → 最新値だけ更新（検知判定の前に必ず呼ぶ）
    calculator_.measure(ctx);

    // 黒線検知で探索終了（チャタリング対策: 最大旋回角付近ではスルー）
    if (shouldAbortByLine(ctx)) {
        finishSearch(ctx, "黒線検知");
        return SceneStatus::Done;
    }

    // ボトル検知 → 計測結果を保存（探索は継続する。終了しない）
    if (bottleJudgement_->judge(ctx)) {
        calculator_.saveLatestMeasurement();
        fprintf(ctx.device.fp, "[%s] ボトル検知、探索を継続\n", label_);
    }

    return runScanStep(ctx);
}

bool BottleSearchScene::shouldAbortByLine(RobotContext& ctx) {
    const bool onLine = lineJudgement_->judge(ctx);

    if (!lineAbortArmed_) {
        const bool armedByAngle = lineAbortArmJudgement_.judge(ctx);
        if (armedByAngle && !onLine) {
            lineAbortArmed_ = true;
        }
        return false;
    }

    if (!onLine) {
        return false;
    }

    // 最大旋回角付近の黒線検知はチャタリング対策でスルー
    const bool nearMaxAngle =
        completedScanAngleRad_ >=
        config_.maxScanAngleRad - config_.lineIgnoreMarginRad;
    return !nearMaxAngle;
}

void BottleSearchScene::onExit(RobotContext& ctx) {
    ctx.device.motor.setPower(0, 0);
    // 2回目の探索完了時に最終確定（1回目では確定しない）
    if (isFinalAttempt_) {
        calculator_.finalize();
    }
    fprintf(ctx.device.fp, "[%s] onExit: 発見=%s\n",
            label_, calculator_.observationCount() > 0 ? "true" : "false");
}
```

### SumoScenario（改修後）

```cpp
// SumoScenario.hpp
class SumoScenario : public IScenario {
private:
    SumoScenarioConfig config_;
    SceneRunner sceneRunner_;
    BottleDetection bottleDetection_;
    BottlePositionCalculator bottleCalculator_;  // 新規
};

// SumoScenario.cpp onEnter の骨子
void SumoScenario::onEnter(RobotContext& ctx) {
    ctx.debug.activeScenario = "SumoScenario";

    // 探索セッション開始時に一度だけリセット
    // （各 BottleSearchScene::onEnter ではリセットしない）
    bottleDetection_.reset();
    bottleCalculator_.reset();

    const BottleSearchSceneConfig searchConfig {
        scanMaxAngleRad,
        scanStepAngleRad,
        config_.scanPauseSec,
        config_.bottleDetectionThresholdMm,
        config_.scanTurnPower,
        config_.headingToleranceRad,
        config_.lineIgnoreMarginRad,   // 新設
    };

    // 手順1/2（既存のまま）
    sceneRunner_.addScene(std::make_unique<DrivingScene>(...));
    sceneRunner_.addScene(std::make_unique<DrivingScene>(...));

    // 手順3/4: ボトル探索（必ず2回実行）
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        bottleCalculator_, searchConfig, false, "Sumo3_BottleSearch1"));
    sceneRunner_.addScene(std::make_unique<BottleSearchScene>(
        bottleCalculator_, searchConfig, true, "Sumo4_BottleSearch2"));

    // 緩和UC:01: フォーク走査（探索で未検出のときだけ実行）
    sceneRunner_.addScene(std::make_unique<ForkScanScene>(bottleDetection_, "Sumo5_ForkScan"));

    // 手順5: ボトル接近
    sceneRunner_.addScene(std::make_unique<BottleApproachScene>(bottleDetection_, approachConfig, "Sumo6_BottleApproach"));

    // 手順6: 押し出し
    sceneRunner_.addScene(std::make_unique<DrivingScene>(...));

    sceneRunner_.start(ctx);
}
```

---

## 実装 TODO チェックリスト

### Phase 1: 基盤クラス新設
- [ ] `BottleObservation.hpp` 新規（`BottleObservation` struct + `IBottleObservationSource`）
- [ ] `BottleDetection.hpp` を struct → class 化（メソッド経由のみ）
- [ ] `BottleDetection.cpp` 新規
- [ ] `BottlePositionCalculator.{hpp,cpp}` 新規
- [ ] `BottleDetectionJudgement.{hpp,cpp}` 新規（`SonarJudgement` の置き換え）

### Phase 2: BottleSearchScene 改修
- [ ] `SonarJudgement` 参照を `BottleDetectionJudgement` に置き換え
- [ ] コンストラクタに `BottlePositionCalculator&` と `isFinalAttempt` を追加
- [ ] `recordDetection()` を削除（`saveLatestMeasurement()` が担当）
- [ ] 毎 tick `calculator_.measure(ctx)` → `bottleJudgement_->judge(ctx)` → `saveLatestMeasurement()` の順序で呼ぶ
- [ ] 検知しても探索を終了しない（Recovering 遷移・Done を返さない）
- [ ] `shouldAbortByLine()` に `lineIgnoreMarginRad` を追加
- [ ] `onExit` で `isFinalAttempt_` なら `calculator_.finalize()` を呼ぶ
- [ ] `onEnter` のスキップ判定（`detection_.found` 参照）を削除

### Phase 3: SumoScenario 結線
- [ ] `BottlePositionCalculator bottleCalculator_` をメンバ追加
- [ ] `onEnter` で `bottleDetection_.reset()` + `bottleCalculator_.reset()`（一度だけ）
- [ ] `BottleSearchScene` 2 インスタンスに `isFinalAttempt`（false/true）を渡す
- [ ] `BottleSearchSceneConfig` に `lineIgnoreMarginRad` を追加
- [ ] `SumoScenarioConfig` に `lineIgnoreMarginRad` を追加

### Phase 4: SonarJudgement 廃止
- [ ] `src/Judgement/SonarJudgement.{hpp,cpp}` を削除
- [ ] 全参照箇所の置き換え確認（grep）

### Phase 5: BottleApproachScene / ForkScanScene 対応
- [ ] `BottleDetection` のメソッド API 化への対応（`found()` / `handled()` / getter）
- [ ] `ForkScanScene` の `detection_.found` → `detection_.found()`、`handled = true` → `markHandled()`

### Phase 6: 検証
- [ ] 超音波センサーの直接アクセス箇所が `BottlePositionCalculator::measure()` のみであることを grep 検証
- [ ] 2探索完走することを確認
- [ ] 1回目検知あり → 2回目でも観測 → 平均座標が反映される
- [ ] 1回目・2回目とも検知なし → `found() == false` → ForkScanScene 実行
- [ ] 黒線検知で探索終了（チャタリング対策で最大旋回角付近はスルー）を確認
- [ ] ビルド・実機検証

---

## 要確認事項（未決定）

### U-19. `lineIgnoreMarginRad` の具体値
- ⏸ **未決定**。チャタリング対策で最大旋回角付近の黒線検知を無視する余裕角度。
  - 例: 180° の探索で最後の 10°〜20° は無視する、など
  - `SumoScenarioConfig` の設定値として追加する。初期値は要検討（例: `10.0 * PI / 180.0`）

### U-20. 探索シーン内の `Recovering` 状態の扱い
- ⏸ **未決定**。検知で終了しなくなったため、`tickRecovering` と `beginHeadingAlign` は **未使用になる可能性**。
  - 削除するか、残すか（例: 最大旋回角到達後の姿勢復帰に使うか）
  - 現状のまま「未使用のまま残す」とコンパイル警告の恐れ

### U-21. `BottleDetection::handled` の初期化責任
- ⏸ **未決定**。
  - `BottlePositionCalculator::reset()` が `detection_.reset()` を呼ぶことで初期化される（プラン本文の案）
  - `handled` は ForkScanScene の管轄のため、`SumoScenario::onEnter` で明示的に `reset()` する方が明確

### U-22. `IBottleAcceptancePolicy` の導入時期
- ⏸ **未決定**。現状は `finalize()` 内に `!observations_.empty()` で判定（実質 `AtLeastOneMeasurementPolicy`）。
  - 将来的に「2回以上」「座標のばらつき」等に変更する場合に分離する
  - 最初から分離するか、必要になった時点で導入するか

### U-23. プラン B（合成 Judgement）の将来
- ⏸ 保留。`BottleSearchScene::tickScanning` の armed 合成と `BottleApproachScene` の heading→distance 直列はそのまま残す
- 必要になった時点で別プランとして検討

### U-24. `DrivingStep::setHeadingTarget` の扱い
- ⏸ 保留。具象 Judgement 直接保持の解消は本プランでは範囲外
- `BottleSearchScene` の `beginHeadingAlign` で使用中

---

## 廃止・不採用の決定メモ

- ❌ `SonarJudgement` は **廃止**（物理デバイス名を持つクラスがセンサーに直接アクセスする構造が不適切）
- ❌ プラン A（`bool` → `JudgementStatus` enum 化）は **不採用**（本質は bool→enum ではない。シーケンス番号で同一観測の再判定を防止する方が本質的）
- ❌ `BottlePositionCalculator` は `IJudgement` を **継承しない**（センサー取得と判定は別責務）
- ❌ `attempt_` を `BottleSearchScene` 内部に持たせる設計は **不採用**（SumoScenario が 2 インスタンス登録済みのため、内部管理だと 4 回探索になり得る）
- ❌ 各 `BottleSearchScene::onEnter` での `bottleCalculator_.reset()` は **不採用**（2回目開始時に1回目の観測が消えるため。`SumoScenario::onEnter` で一度だけ）

---

## 推奨実装順序

1. **Phase 1**（基盤クラス新設）— 型・計算・判定の基盤
2. **Phase 2**（`BottleSearchScene` 改修）— ビジネスロジック本体
3. **Phase 3**（`SumoScenario` 結線）— 統合
4. **Phase 4**（`SonarJudgement` 廃止）— 旧クラス削除
5. **Phase 5**（`BottleApproachScene` / `ForkScanScene` 対応）— API 変更の追随
6. **Phase 6**（検証）— grep・実機確認