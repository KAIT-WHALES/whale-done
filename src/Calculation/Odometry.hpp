#pragma once
#include <cstdint>
#include "utility.hpp"

namespace kait {

// ロボットの位置情報（mm単位、rad単位）
// どのクラスでも汎用的にこのデータ構造を利用できるようにする
struct Position {
    double x;        // X座標 [mm]
    double y;        // Y座標 [mm]
    double heading;  // 車体方位角 [rad]
};

// 左右エンコーダ値から自己位置を推定するオドメトリクラス
class Odometry {
public:
    Odometry();

    // 毎tick呼び出し、左右エンコーダ値から位置を更新する。
    // gyroHeadingRad は必ずラジアンで渡すこと（ジャイロAPIは度を返すため呼び出し側で変換する）。
    void update(int32_t leftEncoder, int32_t rightEncoder, double gyroHeadingRad);

    // 現在の推定位置を取得する
    const Position& getPosition() const;

    // 起動（直近のreset）からの積算走行距離 [mm]（符号なし。バックしても減らない）。
    // 距離判定は「基準点からの差分」をこの値との差分で取る。
    double travelledMm() const;

    // 起動（直近のreset）からの積算回転量 [rad]（符号つき）。
    // ±π の折り返しを跨いでも tick 間の最短差分を足し込むため、
    // 単純な heading の差分では取れない「180度を超える回転量」を扱える。
    double totalRotationRad() const;

    // 位置とエンコーダの記録をリセットする
    void reset();

private:
    Position position_;
    int32_t prevLeftEncoder_;
    int32_t prevRightEncoder_;
    bool initialized_;
    double travelledMm_;
    double totalRotationRad_;

    // 車輪パラメータ
    static constexpr double kWheelDiameterMm = 56.0;   // 車輪直径 [mm]
    static constexpr double kTreadWidthMm = 125.0;      // トレッド幅 [mm]
    // エンコーダ1カウントあたりの移動距離 [mm]（SPIKE Motor: 360カウント/回転）
    static constexpr double kMmPerCount = (kWheelDiameterMm * utility::kPi) / 360.0;
};

}  // namespace kait
