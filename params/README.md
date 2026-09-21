# params/ ― 実機で合わせる値

走ってみて合わせる値（距離・出力・PIDのゲイン・色のしきい値など）は、**ぜんぶここにある**。
C++ のソースには書かない。

| ファイル | 中身 |
|---|---|
| `Lap.yml` `BottleCarry.yml` `Rally.yml` `Sumo.yml` `Goal.yml` | 台本（難所）ごとの値 |
| `Moves.yml` | 走り方（straight / lineTrace / spin / turnTo …）の値 |
| `Color.yml` `Calibration.yml` `Robot.yml` | 色の判定、走る前の準備、車輪とジャイロ |
| `World.yml` | 走行シミュレータの世界（実機には入らない） |
| `presets/*.yml` | 試走会ごとの値ひとそろい |

## どう反映されるか

実機（SPIKE-RT）は起動時にファイルを読めないので、値は `constexpr` のままコンパイルする。

```
params/Lap.yml  ──(make build / make test / make sim)──▶  src/generated/Lap.params.hpp
                                                              ▲
                                        src/Plans/Lap.cpp が include する
```

生成したヘッダは git に入れない（消えても上の3つのどれかが作り直す）。
自分で作り直したいときは `make params-gen`。

## 直しかた

**ブラウザで直す（おすすめ）**

```bash
make params   # http://localhost:8765/ が開く（終了は Ctrl+C）
```

値を直して「保存」（Ctrl+S）すると、この yml が書き変わる。
あとはいつもどおり `make build` → `make upload`。
「◎ 地図で見る」で、その値を使う区間を走行シミュレーションの上で見られる
（`doc/design/plan-guide.md` §12）。

**エディタで直す**

`value:` の数を書き換えるだけでよい。`make params` を開いたままなら「再読み込み」を押す。

## 書き方

```yaml
title: "周回の台本"                        # 画面に出す見出し
file: "src/Plans/Lap.cpp"                  # この値を使う C++ のファイル
header: "src/generated/Lap.params.hpp"     # 作られるヘッダ（file が include している）
groups:                                    # 空行で区切られるまとまり。画面でもこの順に出る
  - params:
      - name: "kLapEnd1Mm"
        note: "区間の終了位置 [mm]。1_直線の終了位置"  # 値の上に出る説明（省いてよい）
        value: 520.0                       # int/double/bool は書かなくてよい（value から分かる）
      - name: "kSeg1Mm"
        type: "double"                     # expr のときだけ、値が無いので type が要る
        expr: "kLapEnd1Mm"                 # 式。画面では表示だけで、編集できない
    note_after: |                          # まとまりの最後に置く説明（省いてよい）
      詳しくは doc/design/plan-guide.md。
```

- `groups` の1つが、生成されるヘッダの「空行で区切られたひとかたまり」になる。
- `name` は C++ の名前そのまま。ファイルをまたいで同じ名前があってもよい（別の名前空間に入る）。
- 1つの yml の中で同じ `name` を二度書くと `make build` が止まる。
- `value` と `expr` は、どちらか一方だけ書く。
- `type` は基本は書かない。`value: 40` なら int、`value: 40.0` なら double、
  `value: true/false` なら bool と YAML の書き方から決まる（**double にしたいなら
  必ず小数点を書く**。`40` は int になる）。`expr` は値を持たないので type が要る。
- `note` は1行でも、`|` を使った複数行でもよい。行末の一言だけ書きたいときも `note` に書く
  （`comment` という別項目は無い。統合してある）。
- 読み書きは PyYAML。Docker イメージには入っているので、`make params` や `make build` は
  そのまま動く（手元の python3 に無ければ自動で Docker の中で動かす）。
  ホストで直接動かしたいなら `sudo apt install python3-yaml`（または `pip install pyyaml`）。

値を新しく足すときは、`params/*.yml` に足すだけでよい。C++ 側は `#include` 済みなので触らなくてよい。
新しいファイルの値を足したいときだけ、yml を1つ作り、`file` のソースに
`#include "generated/<名前>.params.hpp"` を1行足す。

## プリセット（試走会ごとの値ひとそろい）

`make params` の「プリセット保存」で、そのときの値を全部 `params/presets/<名前>.yml` に写す。
「プリセット読込」で、その値を `params/*.yml` へ丸ごと書き戻せる。

```yaml
note: "Lコース。1区間目を伸ばした"
values:
  Lap:                    # params/Lap.yml の値
    kLapEnd1Mm: 555.0
  Moves:
    kMinTurnPower: 35
```

- 差分ではなく**そのときの全部**を写すので、読み込めばそのときの状態にきちんと戻る。
- プリセットに入っているが今は無くなった値は、読み込み時に飛ばして画面に名前が出る。
- git に入れておけば、試走会ごとの値をあとから見比べられる。
