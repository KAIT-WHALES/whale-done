# AGENTS.md

このリポジトリを扱うすべてのAIモデル・エージェントは、以下のルールを必ず順守すること。

## セットアップ・ビルドで困ったとき

ユーザーが Make / Docker の導入、`make build`、`make upload`、USB 書き込みなどで詰まったら、記憶や一般論だけで答えず、必ず次を読んで手順を教えること。

- 導入（GNU Make、Docker、usbipd）: `doc/setup.md`
- ビルドと実機書き込み: `doc/build.md`

ドキュメントに書いてある手順を先に示し、環境（Windows / WSL / Linux）に合わせて具体的な次のコマンドを出すこと。

## コミットメッセージ

AI エージェントと、慣れた開発者はこの節に従う。
初学者は当面 `doc/git.md` の簡易ルール（コミットはやったことだけ、ブランチは `名前/やること`）でよい。

[Conventional Commits](https://www.conventionalcommits.org/ja/v1.0.0/) に従い、要約は日本語で書く。
`<type>` は英語、その後ろの説明は日本語。scope は任意。

```
<type>(任意のscope): 日本語の要約
```

よく使う type:

- `feat`: 新機能
- `fix`: バグ修正
- `docs`: ドキュメント
- `build`: ビルドや Docker / Make
- `refactor`: 挙動を変えない整理
- `chore`: 雑務

例:

```
fix: USB未接続時のエラーを分かりやすくする
docs: セットアップ手順を doc/setup.md に分離する
```

本文が必要なら空行のあとに、なぜその変更かを日本語で書く。

## ソースの構成

層は2枚しかない。**層を増やす提案をする前に `doc/design/redesign.md` を必ず読むこと。**
過去に作って削った抽象（IScenario/IScene/IDriving/IJudgement/Observer/Target 等）と、
削った理由が記録してある。

| ファイル | 役割 |
|---|---|
| `app.cpp` | 入口。準備 → 台本の組み立て → 8msごとに `robot().update()` と `plan.tick()` |
| `src/Plans/*.cpp` | 台本。難所ごとに「区間」を上から並べる。**ふだん編集するのはここだけ** |
| `src/Plan.hpp` / `.cpp` | 区間を順に実行する仕組み。先頭に書き方のカタログがある |
| `src/Moves.cpp` | 走り方（straight/lineTrace/spin/turnTo）の中身。モータへの出力はここだけ |
| `src/Robot.hpp` / `.cpp` | 走行体。センサと、毎周期更新する計測値（`robot()` で触る） |
| `src/Calibration.cpp` | 走る前の明るさ測定とコース選択 |
| `src/Device/` | SPIKEAPIのラッパ。壊れたとき以外は触らない |
| `test/test_plan.cpp` | 区間の実行順序のテスト（`make test`、実機不要） |
| `src/Plans/Calib.cpp` | 誤差の測定（`doc/calibration.md`）。本番の台本とは混ぜない |
| `params/*.yml` | 実機で合わせる値の**正本**。`params/presets/` は試走会ごとの値ひとそろい |
| `tools/params/` | パラメータ調整GUI（`make params`）と yml → C++ の生成（`gen.py`）。PCで動くだけ |
| `tools/rallyroute/` | ETラリーのゲート配置と経路計算（`make rally` のGUI、`route.py` のCLI）。決めた配置は `src/Plans/Rally.cpp` へ書き戻す |
| `tools/calib/` | 誤差のキャリブレーション（`make calib`）。実機で測ったずれから補正値を計算して params/*.yml へ書き戻す |
| `tools/sim/` | 走行シミュレータ（`make sim`・GUIの地図）。`app.cpp` と `src/` をそのままPCでビルドし、SPIKE API（`fake/`）だけ差し替える |

`src/Device/` のラッパが使う SPIKE API を増やしたら、`tools/sim/fake/` の偽物にも足すこと
（`make test` がシミュレータのビルドを確かめる）。コース画像 `tools/sim/course/` は、公式のコースPDF
（50%縮尺）を `pdftoppm -r 25.4`（1画素=2mm）で書き出したもの。

実機で合わせる値は `params/*.yml` に書くこと。台本（やファイル）ごとに1つの yml があり、
**そこが値の正本**である。C++ のソースに `constexpr` を直に書き足さない。
`make build` / `make test` / `make sim` が `params/*.yml` から
`src/generated/*.params.hpp` を作り直し、各ファイルはそれを include している
（生成物なので git には入れない）。

値を1つ足すときは、対応する yml の `groups` に次の2〜3行を足すだけでよい。

```yaml
      - name: "kPushPower"
        note: 押し当てるときの出力（省いてよい）
        value: 40
```

`type`（int/double/bool）は書かない。`value` の書き方（`40`=int、`40.0`=double、`true/false`=bool）
から決まる。式（`kA * 2` など）は `value` の代わりに `expr: "kA * 2"` と書く（このときだけ
`type` が要る）。`make params` の画面では式は表示だけされ、編集はできない。
yml の書き方は `params/README.md`、画面の使い方は `doc/design/plan-guide.md` §12。

試走会ごとの値ひとそろいは `params/presets/*.yml` に保存できる（`make params` の
「プリセット保存」「プリセット読込」）。

距離・角度・距離センサのずれ（`kDistanceScale` / `kHeadingScale` / `kSonarBiasMm`）は
手で決めない。実機で測って `make calib` に計算させる。「距離がずれる」「回りすぎる」と
相談されたら、まず `doc/calibration.md` の手順を示すこと。
まっすぐ走らないという相談は別で、`straight()`（`.straightByBoth`）が向きを保つ側の話なので、
固定の左右差を足す補正は作らないこと。

### 用語

- **区間(Step)** … 「どう走るか」1つ ＋「いつ止まるか」1つ以上。これ以上の構造を持たない。
- **台本(Plan)** … 区間の並び。難所ひとつぶんの攻略手順。

これ以外の語（シーン、シナリオ、判定クラス、走行クラス）はもう使わない。

### 書き方を聞かれたら

新しい走らせ方・区間の作り方を頼まれたら、まず `doc/design/plan-guide.md` と
`src/Plan.hpp` 先頭のカタログを読ませること。原則は次の順で、最初に通ったところで止める。

1. 台本の1行で書く
2. `.move([]{...})` / `.until([]{...})` にラムダで書く
3. 1つの区間の中で状態が移り変わるなら、まず1区間に `.until...()` を並べるだけで
   済まないか疑う（止まらず続けながら監視するだけなら足りる。手本は `Sumo.cpp` の `3_探索`）。
   それでも質の違う動きを交互に繰り返す必要があるときだけ、区間を分けて並べ
   `.skipIf()` で飛ばす（区間をまたぐ値は台本ファイルの変数に置く）
4. それでも足りないときだけ `src/Moves.cpp` に Step のメソッドを1つ足す
   （`untilColorCount` / `untilNear` のように、センサやモータの事情はメソッドの中に閉じ込める）

**台本（`src/Plans/`）の中でクラスを作らない。** 状態を持つクラスで `.move()` を
差し込みたくなったら、先に3と4で書けないかを考え、それでも必要なら作る前にユーザーに相談する。
台本を書く人がハードウェアの制約（モータの保持、センサのモード切替など）を
気にしなければいけない書き方になったら、4で `src/Moves.cpp` 側に吸収する合図である。

「インターフェース1つに実装1つ」「使う場所が1箇所の設定構造体」を作りそうになったら、
3で止まるべき合図である。

### ヒープは32KBしかない

実機のヒープは SPIKE-RT が固定で持つ32KBだけで、増やせない。台本の組み立ては
ここから取るので、使いすぎると**キャリブレーションの直後に落ちる**。
4で `src/Moves.cpp` に足すときは、区間ごとの覚え書きを値ごとに確保せず、structに
まとめて `Step::newState<T>()` で1回だけ確保し、ラムダはその**生ポインタだけ**を
捕まえること（`src/Moves.cpp` の既存のメソッドが手本）。`shared_ptr` や `double` を
捕まえると `std::function` に収まらず、捕獲のぶんヒープのかたまりが1つ増える。
測り方・減らし方・実測値は `doc/design/memory.md`。`make test` が上限を見張っている。

## Git リモート

`origin` だけを使う。本体もドキュメントも同じリポジトリ
（[KAIT-WHALES/whale-done](https://github.com/KAIT-WHALES/whale-done)）にある。
`git pull` / `git push` / PR はすべて `origin`。

`main` にはルールセットを設定してあり直接 push できない。変更は派生ブランチ →
PR 経由で入れる。ユーザーがブランチ作成・staging・commit・push・PR 作成で詰まったら
`doc/git.md` の手順を示すこと。

## 競技・ドメイン資料

`doc/` 配下に競技と走行体の資料が入っている。以前は別リポジトリ
（`domain-doc`）を git subtree で取り込んでいたが、モノレポに統合した。

| ディレクトリ | 中身 |
|---|---|
| `doc/detail/` | 競技規約・モデル審査規約・走行体・開発環境などの詳細 |
| `doc/guide/` | 競技と審査、モデリングの進め方ガイド |
| `doc/reference/` | UML 仕様や審査の傾向など参考資料 |
| `doc/team/` | チームの検討メモ・シーケンス図・クラス図 |

ふつうのドキュメントと同じように、このリポジトリで直接編集して `origin` へ push する。
subtree pull や別リモートへの push はもう不要。
