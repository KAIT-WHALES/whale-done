# AGENTS.md

このリポジトリを扱うすべてのAIモデル・エージェントは、以下のルールを必ず順守すること。

## セットアップ・ビルドで困ったとき

ユーザーが Make / Docker の導入、`make build`、`make upload`、USB 書き込みなどで詰まったら、記憶や一般論だけで答えず、必ず次を読んで手順を教えること。

- 導入（GNU Make、Docker、usbipd）: `doc/setup.md`
- ビルドと実機書き込み: `doc/build.md`
- `origin` と domain-doc の取り違え: `doc/git-remotes.md`

ドキュメントに書いてある手順を先に示し、環境（Windows / WSL / Linux）に合わせて具体的な次のコマンドを出すこと。

## コミットメッセージ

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

### 用語

- **区間(Step)** … 「どう走るか」1つ ＋「いつ止まるか」1つ以上。これ以上の構造を持たない。
- **台本(Plan)** … 区間の並び。難所ひとつぶんの攻略手順。

これ以外の語（シーン、シナリオ、判定クラス、走行クラス）はもう使わない。

### 書き方を聞かれたら

新しい走らせ方・区間の作り方を頼まれたら、まず `doc/design/plan-guide.md` と
`src/Plan.hpp` 先頭のカタログを読ませること。原則は次の順で、最初に通ったところで止める。

1. 台本の1行で書く
2. `.move([]{...})` / `.until([]{...})` にラムダで書く
3. `src/Plans/` にふつうのクラスを1つ書いて `.move()` で差し込む
   （1つの区間の中で「次にやること」が変わるときだけ。手本は `Sumo.cpp` の `BottleScan`）
4. それでも足りないときだけ `src/Moves.cpp` に走り方を1つ足す

「インターフェース1つに実装1つ」「使う場所が1箇所の設定構造体」を作りそうになったら、
3で止まるべき合図である。

## Git リモート

`origin` はこのアプリ本体（[KAIT-WHALES/whale-done](https://github.com/KAIT-WHALES/whale-done)）を指す。
`domain-doc` はドキュメント専用リポジトリで、`git push` の既定先ではない。

`origin` が domain-doc を指している、URL に `domain-doc/.git` のような余分な `/` がある、といった状態では fetch / push が失敗する。確認と直し方は `doc/git-remotes.md` を見ること。

## domain-doc との関係

`doc/domain-doc/` は git subtree として管理されており、単独のリポジトリ
`https://github.com/KAIT-WHALES/domain-doc.git`（リモート名: `domain-doc`）と連携している。

### 基本方針

- **`doc/domain-doc/` 配下のドキュメントは、domain-docリポジトリ側が正（唯一の変更源）とする。**
- **このリポジトリ側から `doc/domain-doc/` 配下を変更してはならない。**
  - ドキュメントの新規作成・編集・削除のいずれも禁止。
  - 編集が必要な場合は、domain-docリポジトリ側で変更し、このリポジトリへ subtree pull で取り込むこと。

### やむを得ずこのリポジトリから変更する場合

1. 変更を行ったら**必ずその場で、すぐに** domain-doc リポジトリへ push すること。
   （変更したまま放置してはならない。）
2. push 手順（domain-doc リポジトリの `main` ブランチへ反映）:
   ```
   git subtree split --prefix=doc/domain-doc -b subtree-push-tmp HEAD
   git push domain-doc subtree-push-tmp:main
   git branch -D subtree-push-tmp
   ```
3. **domain-doc リポジトリと差分が重なった場合（競合・コンフリクト）は、必ず domain-doc 側の変更を優先すること。**
   - このリポジトリ側の変更を捨ててでも、domain-doc 側の内容を採用する。
   - domain-doc 側の変更が正であり、このリポジトリ側の変更はそれに従属するものとして扱う。