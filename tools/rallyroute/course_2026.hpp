// 自動生成: extract_course.py (2026_competition_course_50pct_v0.3.pdf)
// 単位 mm。PDFは1/2スケールのため、実寸はすべて2倍 (kScaleToReal)。
#pragma once
#include <cstddef>

namespace course2026 {

constexpr float kScaleToReal = 2.0f;   // 1/2コース -> 実コース
constexpr float kLineWidth   = 10.0f;  // 黒線幅   (実寸 20mm)
constexpr float kRoadWidth   = 160.0f; // 白帯幅   (実寸 320mm)
constexpr float kCourseW     = 2730.0f;
constexpr float kCourseH     = 1820.0f;

enum class SegType { Straight, Arc };

struct Segment {
  SegType type;
  float length;   // [mm]
  float radius;   // [mm] 直線は0
  float sweep;    // [deg] 直線は0
  int   turn;     // +1:左旋回 -1:右旋回 0:直線
  float x0, y0, x1, y1;  // 始終点 [mm]
  float dist;     // 経路始点からの累積距離 [mm]
};

// L1 (left) 全長 3116.9 mm  (1260,1815) -> (160,163)
constexpr Segment kL1[] = {
  {SegType::Straight,   423.08f,     0.00f,    0.00f,  0,  1260.05f,  1815.00f,  1259.85f,  1391.93f,      0.00f},  // L1-00
  {SegType::Arc,       158.78f,   100.10f,   90.89f, -1,  1259.85f,  1391.93f,  1152.87f,  1297.33f,    423.08f},  // L1-01
  {SegType::Straight,   230.42f,     0.00f,    0.00f,  0,  1152.87f,  1297.33f,   922.46f,  1297.55f,    581.86f},  // L1-02
  {SegType::Arc,       157.85f,   100.10f,   90.35f, -1,   922.46f,  1297.55f,   828.83f,  1404.52f,    812.28f},  // L1-03
  {SegType::Straight,   186.92f,     0.00f,    0.00f,  0,   828.83f,  1404.52f,   828.56f,  1591.43f,    970.13f},  // L1-04
  {SegType::Arc,       157.86f,   100.09f,   90.36f,  1,   828.56f,  1591.43f,   721.13f,  1684.53f,   1157.05f},  // L1-05
  {SegType::Arc,       495.20f,   300.07f,   94.56f,  1,   721.13f,  1684.53f,   408.80f,  1372.92f,   1314.91f},  // L1-06
  {SegType::Arc,       255.06f,   249.82f,   58.50f, -1,   408.80f,  1372.92f,   283.52f,  1163.57f,   1810.11f},  // L1-07
  {SegType::Arc,       248.20f,   199.87f,   71.15f,  1,   283.52f,  1163.57f,   160.34f,   966.15f,   2065.18f},  // L1-08
  {SegType::Straight,   803.56f,     0.00f,    0.00f,  0,   160.34f,   966.15f,   160.35f,   162.59f,   2313.38f},  // L1-09
};
constexpr std::size_t kL1Count = sizeof(kL1) / sizeof(kL1[0]);

// L2 (left) 全長 622.5 mm  (454,809) -> (454,186)
constexpr Segment kL2[] = {
  {SegType::Straight,   622.50f,     0.00f,    0.00f,  0,   453.96f,   808.64f,   454.11f,   186.14f,      0.00f},  // L2-00
};
constexpr std::size_t kL2Count = sizeof(kL2) / sizeof(kL2[0]);

// L3 (left) 全長 1682.3 mm  (160,347) -> (1119,749)
constexpr Segment kL3[] = {
  {SegType::Arc,       237.43f,   150.05f,   90.66f,  1,   160.42f,   346.57f,   312.18f,   196.33f,      0.00f},  // L3-00
  {SegType::Arc,        99.65f,   100.12f,   57.03f, -1,   312.18f,   196.33f,   392.04f,   143.65f,    237.43f},  // L3-01
  {SegType::Arc,        49.09f,    50.09f,   56.15f,  1,   392.04f,   143.65f,   435.38f,   125.00f,    337.08f},  // L3-02
  {SegType::Straight,   661.60f,     0.00f,    0.00f,  0,   435.38f,   125.00f,  1096.97f,   125.22f,    386.16f},  // L3-03
  {SegType::Straight,     6.90f,     0.00f,    0.00f,  0,  1096.97f,   125.22f,  1103.59f,   127.05f,   1047.77f},  // L3-04
  {SegType::Arc,        33.52f,    25.51f,   75.29f,  1,  1103.59f,   127.05f,  1118.65f,   154.47f,   1054.66f},  // L3-05
  {SegType::Straight,   594.07f,     0.00f,    0.00f,  0,  1118.65f,   154.47f,  1118.65f,   748.54f,   1088.18f},  // L3-06
};
constexpr std::size_t kL3Count = sizeof(kL3) / sizeof(kL3[0]);

// R1 (right) 全長 3116.9 mm  (1470,1815) -> (2570,163)
constexpr Segment kR1[] = {
  {SegType::Straight,   423.08f,     0.00f,    0.00f,  0,  1469.95f,  1815.00f,  1470.15f,  1391.93f,      0.00f},  // R1-00
  {SegType::Arc,       158.78f,   100.10f,   90.89f,  1,  1470.15f,  1391.93f,  1577.13f,  1297.33f,    423.08f},  // R1-01
  {SegType::Straight,   230.42f,     0.00f,    0.00f,  0,  1577.13f,  1297.33f,  1807.54f,  1297.55f,    581.86f},  // R1-02
  {SegType::Arc,       157.85f,   100.10f,   90.35f,  1,  1807.54f,  1297.55f,  1901.17f,  1404.52f,    812.28f},  // R1-03
  {SegType::Straight,   186.92f,     0.00f,    0.00f,  0,  1901.17f,  1404.52f,  1901.44f,  1591.43f,    970.13f},  // R1-04
  {SegType::Arc,       157.86f,   100.10f,   90.36f, -1,  1901.44f,  1591.43f,  2008.87f,  1684.53f,   1157.05f},  // R1-05
  {SegType::Arc,       495.20f,   300.07f,   94.56f, -1,  2008.87f,  1684.53f,  2321.20f,  1372.92f,   1314.91f},  // R1-06
  {SegType::Arc,       255.06f,   249.82f,   58.50f,  1,  2321.20f,  1372.92f,  2446.48f,  1163.57f,   1810.11f},  // R1-07
  {SegType::Arc,       248.20f,   199.87f,   71.15f, -1,  2446.48f,  1163.57f,  2569.66f,   966.15f,   2065.17f},  // R1-08
  {SegType::Straight,   803.56f,     0.00f,    0.00f,  0,  2569.66f,   966.15f,  2569.66f,   162.59f,   2313.38f},  // R1-09
};
constexpr std::size_t kR1Count = sizeof(kR1) / sizeof(kR1[0]);

// R2 (right) 全長 622.5 mm  (2277,809) -> (2277,186)
constexpr Segment kR2[] = {
  {SegType::Straight,   622.50f,     0.00f,    0.00f,  0,  2276.83f,   808.64f,  2276.97f,   186.14f,      0.00f},  // R2-00
};
constexpr std::size_t kR2Count = sizeof(kR2) / sizeof(kR2[0]);

// R3 (right) 全長 1682.3 mm  (2570,347) -> (1611,749)
constexpr Segment kR3[] = {
  {SegType::Arc,       237.43f,   150.05f,   90.66f, -1,  2569.59f,   346.57f,  2417.82f,   196.33f,      0.00f},  // R3-00
  {SegType::Straight,    13.75f,     0.00f,    0.00f,  0,  2417.82f,   196.33f,  2404.24f,   194.21f,    237.43f},  // R3-01
  {SegType::Arc,        85.90f,   100.34f,   49.05f,  1,  2404.24f,   194.21f,  2337.97f,   143.65f,    251.18f},  // R3-02
  {SegType::Arc,        49.09f,    50.09f,   56.15f, -1,  2337.97f,   143.65f,  2294.63f,   125.00f,    337.08f},  // R3-03
  {SegType::Straight,   661.60f,     0.00f,    0.00f,  0,  2294.63f,   125.00f,  1633.03f,   125.22f,    386.16f},  // R3-04
  {SegType::Arc,        39.91f,    25.23f,   90.63f, -1,  1633.03f,   125.22f,  1611.35f,   153.96f,   1047.77f},  // R3-05
  {SegType::Straight,   594.58f,     0.00f,    0.00f,  0,  1611.35f,   153.96f,  1611.35f,   748.54f,   1087.68f},  // R3-06
};
constexpr std::size_t kR3Count = sizeof(kR3) / sizeof(kR3[0]);

// ---- 図形 (円・矩形) --------------------------------------------------
enum class ShapeKind { Circle, Rect };

struct Shape {
  ShapeKind kind;
  float cx, cy;  // 中心 [mm]
  float w, h;    // 円は w=h=直径、矩形は 幅・高さ [mm]
};

constexpr Shape kShapes[] = {
  {ShapeKind::Rect,    1365.00f,   907.50f, 2730.00f, 1815.00f},  // F01 緑(マット)四角 2730×1815 (both)
  {ShapeKind::Rect,     763.88f,   553.06f, 1052.24f,  802.59f},  // F02 白四角 1052.24×802.59 (left)
  {ShapeKind::Rect,    1966.12f,   553.06f, 1052.24f,  802.59f},  // F03 白四角 1052.24×802.59 (right)
  {ShapeKind::Rect,     302.88f,   481.85f,  445.00f,  945.00f},  // F04 白四角 445×945 (left)
  {ShapeKind::Rect,    2427.13f,   481.85f,  445.00f,  945.00f},  // F05 白四角 445×945 (right)
  {ShapeKind::Circle,   330.14f,   850.58f,  183.78f,  183.78f},  // F06 白円 Ø183.78 (left)
  {ShapeKind::Circle,  2399.86f,   850.58f,  183.78f,  183.78f},  // F07 白円 Ø183.78 (right)
  {ShapeKind::Rect,     160.35f,   100.00f,  125.00f,  160.00f},  // F08 白四角 125×160 (left)
  {ShapeKind::Rect,    2569.66f,   100.00f,  125.00f,  160.00f},  // F09 白四角 125×160 (right)
  {ShapeKind::Rect,    1155.00f,  1710.00f,   50.00f,  210.00f},  // F10 桃四角 50×210 (left)
  {ShapeKind::Rect,    1575.00f,  1710.00f,   50.00f,  210.00f},  // F11 桃四角 50×210 (right)
  {ShapeKind::Rect,    1240.00f,   675.90f,  100.00f,  100.00f},  // F12 赤四角 100×100 (left)
  {ShapeKind::Rect,    1240.00f,   525.90f,  100.00f,  100.00f},  // F13 青四角 100×100 (left)
  {ShapeKind::Rect,    1240.00f,   375.90f,  100.00f,  100.00f},  // F14 黄四角 100×100 (left)
  {ShapeKind::Rect,    1490.00f,   675.90f,  100.00f,  100.00f},  // F15 赤四角 100×100 (right)
  {ShapeKind::Rect,    1490.00f,   525.90f,  100.00f,  100.00f},  // F16 青四角 100×100 (right)
  {ShapeKind::Rect,    1490.00f,   375.90f,  100.00f,  100.00f},  // F17 黄四角 100×100 (right)
  {ShapeKind::Rect,      55.38f,   538.25f,   50.00f,  157.50f},  // F18 桃四角 50×157.5 (left)
  {ShapeKind::Rect,    2674.63f,   538.25f,   50.00f,  157.50f},  // F19 桃四角 50×157.5 (right)
  {ShapeKind::Rect,    1240.00f,   600.90f,  100.00f,   50.00f},  // F20 白四角 100×50 (left)
  {ShapeKind::Rect,    1240.00f,   450.90f,  100.00f,   50.00f},  // F21 白四角 100×50 (left)
  {ShapeKind::Rect,    1490.00f,   600.90f,  100.00f,   50.00f},  // F22 白四角 100×50 (right)
  {ShapeKind::Rect,    1490.00f,   450.90f,  100.00f,   50.00f},  // F23 白四角 100×50 (right)
  {ShapeKind::Circle,   452.97f,   559.89f,   40.00f,   40.00f},  // F24 赤円 Ø40 (left)
  {ShapeKind::Rect,     453.57f,    40.00f,   40.00f,   40.00f},  // F25 濃灰四角 40×40 (left)
  {ShapeKind::Circle,   453.96f,   684.89f,   40.00f,   40.00f},  // F26 青円 Ø40 (left)
  {ShapeKind::Circle,   454.16f,   434.89f,   40.00f,   40.00f},  // F27 黄円 Ø40 (left)
  {ShapeKind::Circle,   454.16f,   309.89f,   40.00f,   40.00f},  // F28 緑円 Ø40 (left)
  {ShapeKind::Rect,    1240.00f,   202.07f,   40.00f,   40.00f},  // F29 濃灰四角 40×40 (left)
  {ShapeKind::Rect,    1490.00f,   202.07f,   40.00f,   40.00f},  // F30 白四角 40×40 (right)
  {ShapeKind::Circle,  2275.84f,   559.89f,   40.00f,   40.00f},  // F31 赤円 Ø40 (right)
  {ShapeKind::Rect,    2276.44f,    40.00f,   40.00f,   40.00f},  // F32 白四角 40×40 (right)
  {ShapeKind::Circle,  2276.83f,   684.89f,   40.00f,   40.00f},  // F33 青円 Ø40 (right)
  {ShapeKind::Circle,  2277.03f,   434.89f,   40.00f,   40.00f},  // F34 黄円 Ø40 (right)
  {ShapeKind::Circle,  2277.03f,   309.89f,   40.00f,   40.00f},  // F35 緑円 Ø40 (right)
  {ShapeKind::Rect,     591.07f,   559.89f,   25.00f,   25.00f},  // F36 白四角 25×25 (left)
  {ShapeKind::Rect,     591.07f,   434.89f,   25.00f,   25.00f},  // F37 白四角 25×25 (left)
  {ShapeKind::Rect,     591.07f,   309.89f,   25.00f,   25.00f},  // F38 白四角 25×25 (left)
  {ShapeKind::Rect,     716.07f,   684.89f,   25.00f,   25.00f},  // F39 白四角 25×25 (left)
  {ShapeKind::Rect,     716.07f,   559.89f,   25.00f,   25.00f},  // F40 白四角 25×25 (left)
  {ShapeKind::Rect,     716.07f,   434.89f,   25.00f,   25.00f},  // F41 白四角 25×25 (left)
  {ShapeKind::Rect,     716.07f,   309.89f,   25.00f,   25.00f},  // F42 白四角 25×25 (left)
  {ShapeKind::Rect,     841.07f,   684.89f,   25.00f,   25.00f},  // F43 白四角 25×25 (left)
  {ShapeKind::Rect,     841.07f,   559.89f,   25.00f,   25.00f},  // F44 白四角 25×25 (left)
  {ShapeKind::Rect,     841.07f,   434.89f,   25.00f,   25.00f},  // F45 白四角 25×25 (left)
  {ShapeKind::Rect,     841.07f,   309.89f,   25.00f,   25.00f},  // F46 白四角 25×25 (left)
  {ShapeKind::Rect,     966.07f,   684.89f,   25.00f,   25.00f},  // F47 白四角 25×25 (left)
  {ShapeKind::Rect,     966.07f,   559.89f,   25.00f,   25.00f},  // F48 白四角 25×25 (left)
  {ShapeKind::Rect,     966.07f,   434.89f,   25.00f,   25.00f},  // F49 白四角 25×25 (left)
  {ShapeKind::Rect,     966.07f,   309.89f,   25.00f,   25.00f},  // F50 白四角 25×25 (left)
  {ShapeKind::Rect,    1763.94f,   684.89f,   25.00f,   25.00f},  // F51 白四角 25×25 (right)
  {ShapeKind::Rect,    1763.94f,   559.89f,   25.00f,   25.00f},  // F52 白四角 25×25 (right)
  {ShapeKind::Rect,    1763.94f,   434.89f,   25.00f,   25.00f},  // F53 白四角 25×25 (right)
  {ShapeKind::Rect,    1763.94f,   309.89f,   25.00f,   25.00f},  // F54 白四角 25×25 (right)
  {ShapeKind::Rect,    1888.94f,   684.89f,   25.00f,   25.00f},  // F55 白四角 25×25 (right)
  {ShapeKind::Rect,    1888.94f,   559.89f,   25.00f,   25.00f},  // F56 白四角 25×25 (right)
  {ShapeKind::Rect,    1888.94f,   434.89f,   25.00f,   25.00f},  // F57 白四角 25×25 (right)
  {ShapeKind::Rect,    1888.94f,   309.89f,   25.00f,   25.00f},  // F58 白四角 25×25 (right)
  {ShapeKind::Rect,    2013.94f,   684.89f,   25.00f,   25.00f},  // F59 白四角 25×25 (right)
  {ShapeKind::Rect,    2013.94f,   559.89f,   25.00f,   25.00f},  // F60 白四角 25×25 (right)
  {ShapeKind::Rect,    2013.94f,   434.89f,   25.00f,   25.00f},  // F61 白四角 25×25 (right)
  {ShapeKind::Rect,    2013.94f,   309.89f,   25.00f,   25.00f},  // F62 白四角 25×25 (right)
  {ShapeKind::Rect,    2138.94f,   559.89f,   25.00f,   25.00f},  // F63 白四角 25×25 (right)
  {ShapeKind::Rect,    2138.94f,   434.89f,   25.00f,   25.00f},  // F64 白四角 25×25 (right)
  {ShapeKind::Rect,    2138.94f,   309.89f,   25.00f,   25.00f},  // F65 白四角 25×25 (right)
  {ShapeKind::Circle,   160.32f,   402.21f,   22.50f,   22.50f},  // F66 灰円 Ø22.5 (left)
  {ShapeKind::Circle,   528.57f,   747.39f,   22.50f,   22.50f},  // F67 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   528.57f,   622.39f,   22.50f,   22.50f},  // F68 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   528.57f,   497.39f,   22.50f,   22.50f},  // F69 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   528.57f,   372.39f,   22.50f,   22.50f},  // F70 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   528.57f,   247.39f,   22.50f,   22.50f},  // F71 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   653.57f,   747.39f,   22.50f,   22.50f},  // F72 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   653.57f,   622.39f,   22.50f,   22.50f},  // F73 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   653.57f,   497.39f,   22.50f,   22.50f},  // F74 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   653.57f,   372.39f,   22.50f,   22.50f},  // F75 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   653.57f,   247.39f,   22.50f,   22.50f},  // F76 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   778.57f,   747.39f,   22.50f,   22.50f},  // F77 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   778.57f,   622.39f,   22.50f,   22.50f},  // F78 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   778.57f,   497.39f,   22.50f,   22.50f},  // F79 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   778.57f,   372.39f,   22.50f,   22.50f},  // F80 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   778.57f,   247.39f,   22.50f,   22.50f},  // F81 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   903.57f,   747.39f,   22.50f,   22.50f},  // F82 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   903.57f,   622.39f,   22.50f,   22.50f},  // F83 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   903.57f,   497.39f,   22.50f,   22.50f},  // F84 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   903.57f,   372.39f,   22.50f,   22.50f},  // F85 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,   903.57f,   247.39f,   22.50f,   22.50f},  // F86 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,  1028.57f,   747.39f,   22.50f,   22.50f},  // F87 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,  1028.57f,   622.39f,   22.50f,   22.50f},  // F88 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,  1028.57f,   497.39f,   22.50f,   22.50f},  // F89 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,  1028.57f,   372.39f,   22.50f,   22.50f},  // F90 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,  1028.57f,   247.39f,   22.50f,   22.50f},  // F91 薄灰円 Ø22.5 (left)
  {ShapeKind::Circle,  1701.44f,   747.39f,   22.50f,   22.50f},  // F92 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1701.44f,   622.39f,   22.50f,   22.50f},  // F93 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1701.44f,   497.39f,   22.50f,   22.50f},  // F94 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1701.44f,   372.39f,   22.50f,   22.50f},  // F95 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1701.44f,   247.39f,   22.50f,   22.50f},  // F96 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1826.44f,   747.39f,   22.50f,   22.50f},  // F97 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1826.44f,   622.39f,   22.50f,   22.50f},  // F98 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1826.44f,   497.39f,   22.50f,   22.50f},  // F99 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1826.44f,   372.39f,   22.50f,   22.50f},  // F100 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1826.44f,   247.39f,   22.50f,   22.50f},  // F101 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1951.44f,   747.39f,   22.50f,   22.50f},  // F102 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1951.44f,   622.39f,   22.50f,   22.50f},  // F103 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1951.44f,   497.39f,   22.50f,   22.50f},  // F104 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1951.44f,   372.39f,   22.50f,   22.50f},  // F105 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  1951.44f,   247.39f,   22.50f,   22.50f},  // F106 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2076.44f,   747.39f,   22.50f,   22.50f},  // F107 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2076.44f,   622.39f,   22.50f,   22.50f},  // F108 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2076.44f,   497.39f,   22.50f,   22.50f},  // F109 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2076.44f,   372.39f,   22.50f,   22.50f},  // F110 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2076.44f,   247.39f,   22.50f,   22.50f},  // F111 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2201.44f,   747.39f,   22.50f,   22.50f},  // F112 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2201.44f,   622.39f,   22.50f,   22.50f},  // F113 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2201.44f,   497.39f,   22.50f,   22.50f},  // F114 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2201.44f,   372.39f,   22.50f,   22.50f},  // F115 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2201.44f,   247.39f,   22.50f,   22.50f},  // F116 薄灰円 Ø22.5 (right)
  {ShapeKind::Circle,  2569.69f,   402.21f,   22.50f,   22.50f},  // F117 灰円 Ø22.5 (right)
  {ShapeKind::Mark,     160.35f,   515.00f,   10.00f,   50.00f},  // F118 青ライン L50（幅10） (left)
  {ShapeKind::Mark,     453.57f,   125.00f,   50.00f,   10.00f},  // F119 青ライン L50（幅10） (left)
  {ShapeKind::Mark,    1118.65f,   675.90f,   10.00f,   50.00f},  // F120 青ライン L50（幅10） (left)
  {ShapeKind::Mark,    1118.65f,   525.90f,   10.00f,   50.00f},  // F121 青ライン L50（幅10） (left)
  {ShapeKind::Mark,    1118.65f,   375.90f,   10.00f,   50.00f},  // F122 青ライン L50（幅10） (left)
  {ShapeKind::Mark,    1611.35f,   675.90f,   10.00f,   50.00f},  // F123 青ライン L50（幅10） (right)
  {ShapeKind::Mark,    1611.35f,   525.90f,   10.00f,   50.00f},  // F124 青ライン L50（幅10） (right)
  {ShapeKind::Mark,    1611.35f,   375.90f,   10.00f,   50.00f},  // F125 青ライン L50（幅10） (right)
  {ShapeKind::Mark,    2276.43f,   125.00f,   50.00f,   10.00f},  // F126 青ライン L50（幅10） (right)
  {ShapeKind::Mark,    2569.66f,   515.00f,   10.00f,   50.00f},  // F127 青ライン L50（幅10） (right)
};
constexpr std::size_t kShapesCount = sizeof(kShapes) / sizeof(kShapes[0]);

}  // namespace course2026
