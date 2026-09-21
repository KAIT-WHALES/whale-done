#pragma once

namespace kait {

// PCのキーボード。ログを出しているのと同じBluetoothシリアルから、PCで打たれたキーを受け取る。
// 受信バッファに溜まっているぶんだけを読むので、8msの周期タスクの中で呼んでも待たされない。
//
// PC側は、ログを見ているのと同じ Pybricks の Web IDE のターミナル欄で打つ
// （doc/detail/05_開発環境.md の 5.6）。
// 使うのは調整用の台本だけ（本番の走行は何も読まない）。手順は doc/sumo-aim.md。
class Keyboard {
 public:
  // 打たれたキーを1文字返す。まだ何も来ていなければ 0。
  char readKey();
};

}  // namespace kait
