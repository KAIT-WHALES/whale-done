# astah SD 再配置 引き継ぎ仕様書

> **作成日**: 2026-08-25
> **目的**: astah の SD-2, SD-4, SD-5, SD-6 を修正版 mermaid で作り直す作業を別セッションに引き継ぐ
> **対応元ファイル**:
> - `doc/ET相撲_シーケンス図.md`（ローカル）
> - `doc/domain-doc/team/ET相撲_シーケンス図.md`（subtree、内容は同一）

---

## 1. 背景

ユーザーは「astah には SD-2, SD-4, SD-5, SD-6 だけを載せたい」と指示。既存の SD-2, SD-4, SD-5, SD-6 を最新設計で作り直すことが目的。

SD-1, SD-3, SD-7, SD-8 および他の図（クラス図・ユースケース図・etc.）は **触らない**。

---

## 2. ユーザー承認済みプラン

| 項目 | 決定 |
|---|---|
| 既存 SD の扱い | 削除せず「v2」命名で別名追加作成（ユーザー B 案） |
| ライフライン配置 | 手動配置（X座標 100, 250, 400, ... 150 間隔） |
| バックアップ | astah 環境制約で取得不可（スキップ） |
| プラン全体 | 承認済み |

---

## 3. astah 既存 SD の ID（重要）

| SD | 図 ID | 削除可否 |
|---|---|---|
| SD-2 実行：1周期のあいだに起きること | `opko-a35fb51d801214da35fd0c6362c11818` | **触らない**（ユーザー判断） |
| SD-4 ボトル探索シーン | `1442k-a35fb51d801214da35fd0c6362c11818` | **触らない**（ユーザー判断） |
| SD-5 ボトルアプローチシーン | `1couy-a35fb51d801214da35fd0c6362c11818` | **触らない**（ユーザー判断） |
| SD-6 フォーク走査シーン | `1j38q-a35fb51d801214da35fd0c6362c11818` | **触らない**（ユーザー判断） |
| SD-1, SD-3, SD-7, SD-8 | 既存 | **触らない** |

suffix `a35fb51d801214da35fd0c6362c11818` は全 ID で共通。

---

## 4. 完了済み作業

### 4.1 SD-2 v2（途中状態）

#### シーケンス図
- **ID**: `2y2ku-a35fb51d801214da35fd0c6362c11818`
- **qualifiedName**: `シーケンス図::SD-2 v2`

#### ライフライン（7本）

| 表示名 | モデル ID | presentation ID |
|---|---|---|
| `:シナリオ管理` | `2y2ri-...` | `2y2rh-...` |
| `:ET相撲シナリオ` | `2y2z3-...` | `2y2z2-...` |
| `:攻略時間判定` | `2y36o-...` | `2y36n-...` |
| `:シーン管理` | `2y3lu-...` | `2y3lt-...` |
| `:抽象シーン` | `2y3tf-...` | `2y3te-...` |
| `:走行` | `2y410-...` | `2y40z-...` |
| `:判定` | `2y3e9-...` | `2y3e8-...` |

#### メッセージ（16 個、presentation ID は取得済分のみ記載）

| 送信→受信 | メッセージ | モデル ID | presentation ID | Y | 用途 |
|---|---|---|---|---|---|
| SK→ES | シナリオを実行する() | `2y48m-...` | （要取得） | 100 | activate |
| ES→TJ | 判定する() | `2y4nb-...` | （要取得） | 160 | activate |
| TJ→ES | 制限時間を超過したか : bool | `2y56m-...` | （要取得） | 190 | RETURN, deactivate |
| ES→ES | シナリオの終了処理() | `2y5v7-...` | `2y5v5-...` | 230 | alt 分岐1 |
| ES→SM | シーンを実行する() | `2y6le-...` | `2y6lc-...` | 240 | alt 分岐2 開始, activate |
| SM→SC | シーンを実行する() | `2y8oz-...` | `2y8ox-...` | 290 | activate |
| SC→RN | 実行する() | `2ya9v-...` | `2ya9t-...` | 320 |  |
| SC→JD | 判定する() | `2y80u-...` | `2y80s-...` | 350 | activate |
| JD→SC | 終了条件を満たしたか : bool | `2y7hz-...` | `2y7hx-...` | 380 | RETURN, deactivate |
| SC→SM | シーン状態 | `2yb5u-...` | `2yb5s-...` | 410 | RETURN, deactivate |
| SM→SM | シーン終了判定() | `2y9ja-...` | `2y9j8-...` | 440 | 自己メッセージ |
| SM→SC | シーンの終了処理() | `2yce3-...` | （要取得） | 490 | opt 内 |
| SM→ES | シーン状態 (opt 内) | `2ydrm-...` | （要取得） | 520 | opt 内 RETURN |
| SM→ES | シーン状態 (alt 内) | `2yfcb-...` | `2yfc9-...` | 570 | alt 内 RETURN, deactivate |
| ES→SK | シナリオ状態 | `2yhu3-...` | （要取得） | 610 | RETURN, deactivate |
| SK→SK | シナリオが終了した() | `2yh2a-...` | （要取得） | 640 | 自己メッセージ |

---

## 5. 失敗事例と学び

### 5.1 astah API の制約

#### (1) `removeModel` がシーケンス図に対して NullPointerException

```
Cannot invoke "JP.co.esm.caddies.uml.BehavioralElements.Collaborations.UCollaboration.getXMINamespace()"
because the return value of "JP.co.esm.caddies.uml.BehavioralElements.Collaborations.UInteractionDiagram.getCollaboration()" is null
```

- **回避**: 既存図は触らず、新規図を別名で追加作成

#### (2) `saveAsProject`（バックアップ）が astah サンドボックス環境で失敗

- 試したパス: `/tmp/opencode/...`、`C:\Users\...\AppData\Local\Temp`、`C:\Users\...\Documents\ETRobo\2026\.opencode\backups\`
- すべて "Parent directory does not exist"
- **回避**: バックアップはスキップ（リスク承知）

#### (3) `createCombinedFragment` の `operands[].messages` フィールドで型エラー

```
Cannot deserialize value of type `ArrayList<UMLMessageDto>` from Object value (token JsonToken.START_OBJECT)
```

- `operands[].messages` に メッセージ DTO を渡しても `Object` として解釈されてエラー
- **回避**: `messages` フィールドは使用せず、`targetPresentationIds` でプレゼンテーション ID を渡す

#### (4) `createCombinedFragment` の `operands` で複数オブジェクトを渡しても 1 個しか作成されない

- `operands` に 2 個のオブジェクトを指定 → 1 個だけ作成
- **回避**: `addInteractionOperand` で 1 個ずつ追加

#### (5) `addInteractionOperand` は `targetPresentationIds` 必須

```
RuntimeException - targetPresentationIds is required for addInteractionOperand
```

- **回避**: `addInteractionOperand` 呼び出し時に `targetPresentationIds` を必ず指定

#### (6) XML の `<item>` 二重ネストでエラー

- `operands[0].targetPresentationIds` の中に `<item>` を入れ、その中にさらに `<item>` を入れるとエラー
- **正しい形**:
  ```xml
  <targetPresentationIds>
    <item>id1</item>
    <item>id2</item>
  </targetPresentationIds>
  ```
- **誤った形**:
  ```xml
  <targetPresentationIds>
    <item>
      <item>id1</item>
      <item>id2</item>
    </item>
  </targetPresentationIds>
  ```

#### (7) operator は小文字

- `"ALT"` はエラー（受理されない値）
- `"alt"`, `"opt"`, `"loop"`, `"par"` 等は OK

---

## 6. 推奨アプローチ（次のセッション向け）

### 6.1 ライフライン・メッセージ作成
通常の `getOrCreateLifeline` / `createMessage` で作成可能（動作確認済み）。

### 6.2 複合フラグメント作成 推奨手順

**Step 1**: 空の複合フラグメントを作成（operand 1個 + ガード「Guard」）

```typescript
createCombinedFragment({
  umlCombinedFragment: {
    operator: 'alt',
    targetPresentationIds: [lifeline1, lifeline2, ...],
  },
  umlDiagram: { id: SD-2-v2, qualifiedName: 'シーケンス図::SD-2 v2', type: 'SEQUENCE' }
});
```

**Step 2**: 追加の operand を `addInteractionOperand` で作成（ガード付き）

```typescript
addInteractionOperand({
  umlOperand: {
    combinedFragmentId: 'combinedFragmentId',
    guard: '[制限時間内]',
    targetPresentationIds: [message1_presId, message2_presId, ...],
  },
  umlDiagram: { id: SD-2-v2, ... }
});
```

**Step 3**: 必要なら `setInteractionOperandTargets` で operand のターゲットを変更

### 6.3 `messages` フィールドは使用しない
astah API 経由では型エラーになる。`targetPresentationIds` を使う。

### 6.4 複合フラグメント内の複合フラグメント（ネスト）
- alt 内側に opt を作る場合、外側の alt をまず作成 → 内側に opt を作成
- `addInteractionOperand` で内側の opt を作る

---

## 7. 残作業（次セッションで実施）

### 7.1 SD-2 v2 完成（途中）

- [ ] 既存 alt の削除（ID `2yqm3-...`、前回 removeModel で "metadata missing" 返答のため削除未確認）
- [ ] 新しい alt を作成（operand 1個、ガード「Guard」、ライフライン presentation ID 指定）
- [ ] `addInteractionOperand` で 2個目の operand（ガード「[制限時間を超過した]」）を追加
- [ ] `addInteractionOperand` で 3個目の operand（ガード「[制限時間内]」）を追加
- [ ] opt（ガード「[シーン状態 ≠ 実行中]」）を内側に作成
- [ ] 各 operand にメッセージ presentation を `targetPresentationIds` で割り当て
- [ ] 未取得のメッセージ presentation ID を `getPresentationByModelId` で取得

### 7.2 SD-4 v2 作成

#### ライフライン（8本、x=100 から 150 間隔）
- `:シーン管理` (SM)
- `:ボトル探索シーン` (SC)
- `:ボトル座標計算` (BC)
- `:ボトル検知判定` (BJ)
- `:色判定` (CJ)
- `:自己位置推定` (PE)
- `:逆転旋回` (RT)
- `:目標角度判定` (HJ)

#### メッセージ・複合フラグメント
修正版 mermaid（`doc/ET相撲_シーケンス図.md` §6）に基づいて作成：
- opt「距離値 ＜ 検出距離閾値」
- alt「力士ボトルを検知した」else「開始ラインを離脱したあと黒線を再検知した」else「最大旋回角に到達した」else

### 7.3 SD-5 v2 作成

#### ライフライン（7本）
- `:シーン管理` (SM)
- `:ボトルアプローチシーン` (SC)
- `:ボトル座標計算` (BC)
- `:直進走行` (ST)
- `:逆転旋回` (RT)
- `:状態到達判定` (AJ)
- `:目標角度判定` (HJ)

#### メッセージ・複合フラグメント
- opt「シーンの開始状態」
- alt「Y軸方向へ前進中」else「左へ90°旋回中」else「X軸方向へ前進中」

### 7.4 SD-6 v2 作成

#### ライフライン（8本）
- `:シーン管理` (SM)
- `:フォーク走査シーン` (SC)
- `:ボトル検知判定` (BJ)
- `:ボトル座標計算` (BC)
- `:自己位置推定` (PE)
- `:直進走行` (ST)
- `:逆転旋回` (RT)
- `:状態到達判定` (AJ)

#### メッセージ・複合フラグメント
- alt「力士ボトルを検知した」else「y座標が300mmに到達した」else
  - 内側 alt「X軸方向を走査中」else「折り返しの旋回中」
- AJ 呼び出し（`y座標が300mmに到達したか : bool`）を追加する必要あり

---

## 8. 修正版 mermaid 抜粋

### SD-2（修正版）
```mermaid
sequenceDiagram
  participant SK as :シナリオ管理
  participant ES as :ET相撲シナリオ
  participant TJ as :攻略時間判定
  participant SM as :シーン管理
  participant SC as :抽象シーン
  participant RN as :走行
  participant JD as :判定

  SK ->>+ ES : シナリオを実行する()

  ES ->>+ TJ : 判定する()
  TJ -->>- ES : 制限時間を超過したか : bool

  alt [制限時間を超過した]
    ES ->> ES : シナリオの終了処理()
  else [制限時間内]
    ES ->>+ SM : シーンを実行する()

    SM ->>+ SC : シーンを実行する()
    SC ->> RN : 実行する()
    SC ->>+ JD : 判定する()
    JD -->>- SC : 終了条件を満たしたか : bool
    SC -->>- SM : シーン状態

    SM ->> SM : シーン終了判定()

    opt [シーン状態 ≠ 実行中]
      SM ->> SC : シーンの終了処理()
      SM -->> ES : シーン状態
    end

    SM -->>- ES : シーン状態
  end

  ES -->>- SK : シナリオ状態

  SK ->> SK : シナリオが終了した()
```

### SD-4（修正版）
```mermaid
sequenceDiagram
  participant SM as :シーン管理
  participant SC as :ボトル探索シーン
  participant BC as :ボトル座標計算
  participant BJ as :ボトル検知判定
  participant CJ as :色判定
  participant PE as :自己位置推定
  participant RT as :逆転旋回
  participant HJ as :目標角度判定

  SM ->>+ SC : シーンを実行する()

  SC ->>+ PE : 現在座標を計算する()
  PE -->>- SC : 現在座標 : 状態

  SC ->>+ BJ : 判定する()
  BJ ->>+ BC : 平均距離を計算する()
  BC -->>- BJ : 平均距離 : float
  BJ -->>- SC : 力士ボトルを検知したか : bool

  opt [距離値 ＜ 検出距離閾値]
    SC ->> BC : 計測結果を保存する()
  end

  SC ->>+ CJ : 判定する()
  CJ -->>- SC : 黒線を検知したか : bool

  SC ->>+ HJ : 判定する()
  HJ -->>- SC : 最大旋回角に到達したか : bool

  opt [力士ボトルを検知した]
    SC ->> RT : 停止する()
    SC -->>- SM : 実行終了（発見）
  end

  opt [開始ラインを離脱したあと黒線を再検知した]
    SC ->> RT : 停止する()
    SC -->>- SM : 実行終了（未発見）
  end

  opt [最大旋回角に到達した]
    SC ->> RT : 停止する()
    SC -->>- SM : 実行終了（未発見）
  end

  opt [else]
    SC ->> RT : 実行する()
    SC -->>- SM : 実行中
  end

  SC -->>- SM : シーン状態
```

### SD-5（修正版）
```mermaid
sequenceDiagram
  participant SM as :シーン管理
  participant SC as :ボトルアプローチシーン
  participant BC as :ボトル座標計算
  participant ST as :直進走行
  participant RT as :逆転旋回
  participant AJ as :状態到達判定
  participant HJ as :目標角度判定

  SM ->>+ SC : シーンを実行する()

  opt [シーンの開始状態]
    SC ->>+ BC : 平均距離を計算する()
    BC -->>- SC : 平均距離 : float
    SC ->>+ BC : 平均角度を計算する()
    BC -->>- SC : 平均角度 : float
    SC ->>+ BC : ボトル座標を計算する()
    BC -->>- SC : ボトル座標 : 状態
  end

  alt [Y軸方向へ前進中]
    SC ->> ST : 実行する()
    SC ->>+ AJ : 判定する()
    AJ -->>- SC : y座標に到達したか : bool
  else [左へ90°旋回中]
    SC ->> RT : 実行する()
    SC ->>+ HJ : 判定する()
    HJ -->>- SC : 目標角度に到達したか : bool
  else [X軸方向へ前進中]
    SC ->> ST : 実行する()
    SC ->>+ AJ : 判定する()
    AJ -->>- SC : x座標に到達したか : bool
  end

  SC -->>- SM : シーン状態
```

### SD-6（修正版）
```mermaid
sequenceDiagram
  participant SM as :シーン管理
  participant SC as :フォーク走査シーン
  participant BJ as :ボトル検知判定
  participant BC as :ボトル座標計算
  participant PE as :自己位置推定
  participant ST as :直進走行
  participant RT as :逆転旋回
  participant AJ as :状態到達判定

  SM ->>+ SC : シーンを実行する()

  SC ->>+ PE : 現在座標を計算する()
  PE -->>- SC : 現在座標 : 状態

  SC ->>+ BJ : 判定する()
  BJ ->>+ BC : 平均距離を計算する()
  BC -->>- BJ : 平均距離 : float
  BJ -->>- SC : 力士ボトルを検知したか : bool

  SC ->>+ AJ : 判定する()
  AJ -->>- SC : y座標が300mmに到達したか : bool

  alt [力士ボトルを検知した]
    SC ->> ST : 停止する()
    SC -->> SM : 実行終了（発見）
  else [y座標が300mmに到達した]
    SC ->> ST : 停止する()
    SC -->> SM : 実行終了（未発見）
  else
    alt [X軸方向を走査中]
      SC ->> ST : 実行する()
      SC ->>+ AJ : 判定する()
      AJ -->>- SC : 走査端に到達したか : bool
    else [折り返しの旋回中]
      SC ->> RT : 実行する()
    end
    SC -->> SM : 実行中
  end

  SC -->>- SM : シーン状態
```

---

## 9. 命名規則

- 新規 SD は `シーケンス図::SD-X v2` で作成
- 既存 SD（v1）は **削除せず残す**（ユーザー判断）
- 提出時に astah UI で手動削除する想定

---

## 10. 既知の astah MCP ツール

| 用途 | ツール |
|---|---|
| 図・モデル取得 | `getCurrentDiagram`, `getDiagramIdsInProject`, `getModelByIdOrQualifiedName`, `getModelIdsInCurrentDiagram`, `getPresentationByModelId` |
| ライフライン作成 | `getOrCreateLifeline` |
| メッセージ作成 | `createMessage` |
| 複合フラグメント | `createCombinedFragment`, `addInteractionOperand`, `setInteractionOperandTargets`, `removeModel` |
| 図の作成 | `getOrCreateSequenceDiagram` |

---

## 11. 次のセッションで最初に行うこと

1. **このドキュメントを最初に読む**
2. astah 接続確認: `servers_hasProject`
3. SD-2 v2 の現状確認: `openDiagram` (id: `2y2ku-...`)
4. SD-2 v2 の未取得メッセージ presentation ID を `getPresentationByModelId` で取得
5. 推奨アプローチ §6.2 に従って alt/opt 複合フラグメントを完成
6. SD-4 v2, SD-5 v2, SD-6 v2 を順次作成
7. 完了後、ユーザーに動作確認を依頼

---

## 12. 関連コミット

- `4608f71`: `fix(doc): ET相撲シーケンス図の mermaid 記法を統一`
- `3d417ce`: `docs(subtree): ET相撲シーケンス図を最新版で上書き`
- SD-2 v2 図は astah プロジェクト内のみ（未コミット）
