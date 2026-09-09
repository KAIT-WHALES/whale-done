# UML 2.5.1 仕様書 リファレンス（ETロボコン向け抜粋）

出典: **OMG Unified Modeling Language, v2.5.1**（`formal/2017-12-05`, 2017年12月, 796ページ）

> **位置づけ: 参考資料。** 普段は [GUIDE_シーケンス図.md](../guide/05_シーケンス図.md) /
> [GUIDE_モデリング手順.md](../guide/04_モデリング手順.md) / [GUIDE_モデルと用語.md](../guide/03_モデルと用語.md) を見れば足りる。
> **表記が正しいか揉めたとき**にここを引く。さらに厳密な話は仕様書本体が正本。

---

## 1. 仕様書の構成（どこを見ればいいか）

| 節 | 内容 | 開始頁 | ETロボコンでの用 |
|---|---|---|---|
| 1〜6 | Scope / Conformance / 用語 / 表記規約 | 1 | — |
| 7 | Common Structure | 21 | 依存・制約の基礎 |
| 8 | Values | 89 | — |
| 9 | Classification | 97 | **クラス図の属性・操作・可視性** |
| 10 | Simple Classifiers | 167 | インタフェース |
| 11 | Structured Classifiers | 183 | **クラス図の関連・多重度・集約** |
| 12 | Packages | 241 | パッケージ図（app/unit/platform） |
| 13 | Common Behavior | 285 | Behavior の一般意味論、トリガ |
| **14** | **StateMachines** | **305** | **ステートマシン図** |
| 15 | Activities | 373 | アクティビティ図 |
| 16 | Actions | 441 | アクションの詳細 |
| **17** | **Interactions** | **565** | **シーケンス図・コミュニケーション図** |
| **18** | **UseCases** | **639** | **ユースケース図** |
| 19 | Deployments | 653 | — |
| 20 | InformationFlows | 669 | — |
| 21 | Primitive Types | 677 | Boolean / Integer / Real / String / UnlimitedNatural |
| 22 | Standard Profile | 679 | «create» «destroy» 等の標準ステレオタイプ |
| **Annex A** | **Diagrams（normative）** | **683** | **図の枠・ヘッダ・14種類の図** |
| Annex B | UML Diagram Interchange | 687 | ツール間交換（astah等の内部） |
| Annex C | Keywords | 745 | キーワード一覧 |
| **Annex D** | **Tabular Notation for Sequence Diagrams** | **749** | シーケンス図の表形式表記（任意） |
| Annex E | XMI Serialization and Schema | 753 | — |

---

## 2. 図の共通ルール（Annex A・規定）

### 2.1 図の構造

> 各図は**内容領域（contents area）**を持つ。**オプションで枠（frame）と見出し（heading）**を付けられる。

- 枠は長方形。**ポートや entry/exit point のように図の境界に付く要素がある場合に主に使う**
- **不要なら枠は省略してよい。枠を省略した場合、見出しも省略する**
- 内容領域の**主要な図形が図の種類を決める**（クラス記号が主ならクラス図）

### 2.2 見出しの書式

見出しは**左上隅の角を落とした長方形（name tag）**の中の文字列で、書式は：

```
[<kind>]<name>[<parameters>]
```

**kind の正式な長形**

```
activity / class / component / deployment / interaction / package / state machine / use case
```

**kind の略記（仕様に列挙されているもの）**

| 略記 | 対象 |
|---|---|
| `act` | activity frames |
| `cmp` | component frames |
| `dep` | deployment frames |
| **`sd`** | **interaction frames（シーケンス図）** |
| `pkg` | package frames |
| **`stm`** | **state machine frames** |
| `uc` | use case frames |

> ⚠️ **`class` の略記は仕様の略記リストに載っていない。**
> 競技規約の用語表が使っている `class:` は ETロボコン独自の表記。
> モデル内で使う分には構わないが、「UML 2.5.1 の正式な略記」ではない点は知っておく。
> 長形の `class` を使えば仕様どおり。

### 2.3 図の種類は14

構造図と振舞い図の2大分類。

| 分類 | 図 | 定義されている節 |
|---|---|---|
| 構造 | Class Diagram | Structured Classifiers |
| 構造 | Object Diagram | Classification |
| 構造 | Package Diagram | Packages |
| 構造 | Component Diagram | Structured Classifiers |
| 構造 | Composite Structure Diagram | Structured Classifiers |
| 構造 | Deployment Diagram | Deployments |
| 構造 | Profile Diagram | Packages |
| 振舞い | **Use Case Diagram** | Use Cases |
| 振舞い | **Activity Diagram** | Activities |
| 振舞い | **State Machine Diagram** | State Machines |
| 振舞い（相互作用） | **Sequence Diagram** | Interactions |
| 振舞い（相互作用） | **Communication Diagram** | Interactions |
| 振舞い（相互作用） | Interaction Overview Diagram | Interactions |
| 振舞い（相互作用） | Timing Diagram | Interactions |

> **太字がETロボコンで使う図。** ベーシックの提出モデルはこの5〜6種類で足りる。
> なお仕様は「この分類は論理的な整理であって、**種類の境界は厳密には強制されない**」と注記している。

---

## 3. Clause 17 Interactions（シーケンス図）

### 3.1 意味論の骨格

> Interaction の意味論は **[P, I] の対**で表される。**P は妥当なトレース（valid traces）の集合、
> I は不当なトレース（invalid traces）の集合**。2つの Interaction は、このトレース集合の対が
> 等しいとき等価である。

これが `neg`（不当なトレースを表す）と `assert`（唯一妥当な継続を表す）が存在する理由。
普段は P（妥当なトレース）だけを考えればよい、と仕様自身が書いている。

### 3.2 時間の扱い（誤解しやすい）

- 各ライフラインは時間軸。**時間は上から下へ進む**
- **2つのイベント間の距離は、時間の量を一切表さない。非ゼロの時間が経過したことだけを表す**
- **グローバルな時間の概念は仮定されない**
- インスタンス間の唯一の依存関係は「**メッセージは受信される前に送信されなければならない**」
- coregion や `par` が無ければ、各ライフライン上のイベントは**全順序**とみなす
- 全体としては**半順序（partial order）**が課される

### 3.3 相互作用図の4バリアント（17.1.4）

| 図 | 焦点 |
|---|---|
| **Sequence Diagram** | 最も一般的。**ライフライン間のメッセージ交換**に焦点 |
| **Communication Diagram** | アーキテクチャ的な視点。ライフライン間の弧にメッセージと順序を付ける |
| Interaction Overview Diagram | 制御フローの概観。アクティビティ図に似た記法だが**意味論は全く異なる** |
| Timing Diagram | 時間を論じるのが主目的のとき。**適合ツールに実装義務はない** |

加えて **Annex D の Interaction Tables（表形式）**という任意の記法もある。

### 3.4 要素と記法

| 要素 | 記法 |
|---|---|
| **Lifeline** | 上端の四角＋下に伸びる線 |
| **ExecutionSpecification** | ライフライン上の**細い長方形（灰または白）**。**幅広のラベル付き長方形**で、実行したアクション名を書いてもよい。**重なりは長方形を重ねて**表す |
| **OccurrenceSpecification** | メッセージの端、または実行仕様の開始/終了にある**単なる構文上の点** |
| **StateInvariant** | ライフライン上に**波括弧 `{}` で囲んだテキスト**。**状態記号**でもよい。適合ツールは **Note** で示してもよい |
| **Gate（formal gate）** | 枠の**内側の境界上の点**。メッセージの端。明示的な名前を付けられる |
| **DestructionOccurrenceSpecification** | ライフライン下端の **×** |
| **Continuation** | **State と同じ記号**。複数ライフラインにまたがってよい |
| **Coregion** | 1本のライフライン内で順序が無関係な区間を示す `par` の短縮記法 |

### 3.5 メッセージの矢印（17.4.4.1・正確な規定）

> 線または矢じりの形がメッセージの性質を反映する。

| messageSort | 線 | 矢じり |
|---|---|---|
| `asynchCall` / `asynchSignal` | 実線 | **開いた矢（open arrow head）** |
| `synchCall` | 実線 | **塗りつぶした矢（filled arrow head）** |
| `reply` | **破線** | **開いた矢 または 塗りつぶした矢のどちらでもよい** |
| `createMessage` | **破線** | 開いた矢 |
| `deleteMessage` | — | **DestructionOccurrenceSpecification（×）で終わらなければならない** |
| **lost message** | — | **矢の終端に小さな黒丸** |
| **found message** | — | **開始端に小さな黒丸** |

線は「送信イベントから受信イベントへ辿ったとき、**各線分が水平か下向き**」でなければならない。
送信と受信が**同じライフライン上**にあってもよい（自己メッセージ）。

> ⚠️ 「reply は開いた矢じりに限る」は誤り。**仕様は open でも filled でもよいとしている。**

### 3.6 メッセージラベルの書式（BNF）

```
<message-label> ::= <request-message-label> | <reply-message-label> | '*'

<request-message-label> ::= <message-name> [ '(' [<input-argument-list>] ')' ]
<input-argument-list>   ::= <input-argument> [ ',' <input-argument> ]*
<input-argument>        ::= [<in-parameter-name> '='] <value-specification> | '-'

<reply-message-label>   ::= [<assignment-target> '='] <message-name>
                            [ '(' [<output-argument-list>] ')' ] [ ':' <value-specification> ]
```

- `'-'` は**ワイルドカード引数**
- メッセージが signature を持つ場合、`message-name` は**参照する Operation または Signal の名前**
  → **これが「クラス図の操作 ⇔ シーケンス図のメッセージ名」が一致すべき根拠**
- 引数リストを省略した場合、signature の全 in/inout パラメータがワイルドカードになる
- 応答メッセージの同一性が明らかなとき（呼び出しが1つしかない実行区間内の唯一の応答など）、
  **ラベルを省略して図を簡潔にしてよい**
- `*` は「任意の型のメッセージ」を表す短縮形（ステートマシンのアスタリスクトリガに対応）

### 3.7 複合フラグメント（CombinedFragment）

**記法**
- **実線の長方形**。オペレータは**左上隅の五角形（ペンタゴン）**の中に書く
- オペランドは**破線の水平線**で区切る
- **ペンタゴンに複数のオペレータを書ける。これは入れ子の短縮形**（`sd strict` は sd の中に strict を入れ子にしたのと同じ）

**ガード（InteractionConstraint）**
```
<interactionconstraint> ::= '[' ( <Boolean-expression> | 'else' ) ']'
```
- **角括弧で囲む**
- 置く位置は「**最初のイベントが起きるライフラインの上**」
- **省略された場合は true とみなす**

**12個の相互作用オペレータの意味論**

| オペレータ | 意味論（仕様の要旨） |
|---|---|
| `alt` | 振舞いの選択。**高々1つ**のオペランドが選ばれる。選ばれるオペランドはガードが真でなければならない。**`else` は他の全ガードの選言の否定**。**どのガードも真でなければ、どのオペランドも実行されず、囲むフラグメントの残りが実行される** |
| `opt` | オペランドが起きるか、何も起きないか。**中身のあるオペランド1つと空のオペランド1つの `alt` と意味的に等価** |
| `break` | オペランドが、**囲むフラグメントの残りの代わりに**実行される。ガードが真ならオペランドが選ばれ残りは無視される。**囲むフラグメントの全ライフラインをカバーすべき** |
| `par` | 並行マージ。各オペランド内の順序が保たれる限り、**任意の順にインターリーブ**してよい |
| `seq` | **弱い順序（既定）**。①各オペランド内の順序は保たれる ②**異なるライフライン上の異なるオペランドのイベントは任意の順** ③同じライフライン上なら先のオペランドが先 |
| `strict` | 厳密な順序。**フラグメント内の第1レベル**のオペランドに厳密な順序を課す |
| `neg` | オペランドのトレースが**不当（invalid）**であると定義する |
| `critical` | クリティカル領域。**そのトレースは他のイベントにインターリーブされない**（原子的に扱われる）。`par` に囲まれていても割り込ませない |
| `ignore` | この複合フラグメント内で**示されていないメッセージ型**がある。実行時に現れても暗黙に無視される |
| `consider` | この複合フラグメント内で**考慮すべき**メッセージを指定する。他をすべて ignore するのと等価 |
| `assert` | オペランドの系列が**唯一妥当な継続**。他はすべて不当なトレースになる。**ignore / consider と組み合わせることが多い** |
| `loop` | オペランドを繰り返す |

`ignore` / `consider` はメッセージ名を波括弧で列挙する：
```
('ignore' | 'consider') '{' <message-name> [',' <message-name>]* '}'
```
`assert consider {msgA, msgB}` のように他のオペレータと組み合わせられる。

**loop の書式**
```
'loop' [ '(' <minint> [ ',' <maxint> ] ')' ]
```
- `<minint>` は非負整数、`<maxint>` は `<minint>` 以上の非負整数または `*`（無制限）
- **`<minint>` だけなら minint = maxint**（＝ちょうどその回数）
- **`loop` だけなら 下限0・上限無制限**
- ガードにブール式を含められる。**最小回数を実行した後にブール式が偽になればループは終了する**
- ループが別途 InteractionConstraint を持つ場合、**最小回数の指定にかかわらず、その式が真の間だけ継続する**

### 3.8 シーケンス図に置ける要素の一覧（Table 17.1 / 17.2）

**ノード**: Frame / Lifeline / ExecutionSpecification / InteractionUse / CombinedFragment /
StateInvariant / Continuation / Coregion / DestructionOccurrenceSpecification /
DurationConstraint・DurationObservation / TimeConstraint・TimeObservation

**パス**: Message / LostMessage / FoundMessage / GeneralOrdering

> **DurationConstraint と TimeConstraint は正式にシーケンス図の構成要素。**
> 制御周期や競技時間の制約を書ける（Mermaidには無いのでNoteで代用し、astahで正式記法にする）。

### 3.9 Annex D: 表形式のシーケンス図（任意記法）

シーケンス図を**表**で表す規定もある。列は15項目：
Lifeline Class / Lifeline Instance / Constraint / Message Sending Class / Message Sending Instance /
Diagram ID / Generated instance name / Sequence Number / Weak Order / Message name / Parameter /
Return value / Message Receiving Class / Message Receiving Instance / Other End

- 複合フラグメントは**角括弧付きのインデックス**で表す
- InteractionUse は `ref(M.sq)` のように**括弧付きの Diagram ID**で表す

> 使う機会はまず無いが、「シーケンス図の情報を表で持てる」ことは知っておくと、
> テスト仕様やレビュー表を作るときに発想の助けになる。

---

## 4. Clause 14 StateMachines（ステートマシン図）

### 4.1 状態の区画

| 区画 | 内容 |
|---|---|
| 名前区画 | 状態名。**同じ図に同名の状態を2回出すのは望ましくない**。名前タブを使うなら名前区画は使わない（逆も同様） |
| 内部活動区画 | `entry` / `exit` / `do` |
| 内部遷移区画 | 内部遷移のリスト |

**内部活動の書式**
```
<behavior-type-label> [ '/' <behavior-expression> ]
```

| ラベル | 意味（仕様の定義） |
|---|---|
| `entry` | **状態への入場時**に実行される Behavior |
| `exit` | **状態からの退出時**に実行される Behavior |
| `do` | **その状態にある間ずっと**、または式で指定された計算が完了するまで実行される進行中の Behavior（doActivity） |

例：
```
entry/ turn on main light
do/    flash secondary light
exit/  turn off main light; turn off secondary light
```

> テキストの behavior expression の代わりに、**別の図（アクティビティ図など）で表現してもよい**、
> と仕様が明記している。処理が複雑なら図に逃がしてよい。

### 4.2 内部遷移の書式

```
{<trigger>}* [ '[' <guard> ']' ] [ '/' <behavior-expression> ]
```

### 4.3 遷移（Transition）の書式

```
[<trigger> [',' <trigger>]* [ '[' <guard> ']' ] [ '/' <behavior-expression> ]]
```

- トリガは**複数書ける**（カンマ区切り）
- **ガードはブール式**
- `/` の後ろが effect Behavior
- **SignalEvent トリガと CallEvent トリガは構文上区別できない**。宣言側で区別する

> ⚠️ 昨年の審査コメントに「**ステートマシン図のガード条件のカッコの記号が間違っています**」という
> 指摘があった。ガードは **角括弧 `[ ]`**、内部活動は `/` の後ろ。ここを取り違えると減点される。

---

## 5. ETロボコンで実際に効く要点（まとめ）

| 論点 | 仕様の規定 |
|---|---|
| 図に枠は要るか | **任意**。枠を省略したら見出しも省略する |
| 見出しの書式 | `[<kind>]<name>[<parameters>]`、左上の角落とし長方形 |
| シーケンス図の略記 | **`sd`**（`interaction` の略記） |
| ステートマシン図の略記 | **`stm`** |
| クラス図の略記 | **仕様の略記リストには無い**。長形 `class` を使うのが安全 |
| ガードの書き方 | `[条件]`。**省略すると true** |
| `alt` のガードが全部偽なら | **何も実行されず、囲むフラグメントの残りが実行される** |
| `loop` の回数指定 | `loop(min[,max])`、`*` は無制限、`loop` だけなら 0..無制限 |
| 戻りメッセージ | **破線**。矢じりは open でも filled でもよい |
| 同期呼び出し | 実線＋**塗りつぶし**の矢じり |
| 非同期 | 実線＋**開いた**矢じり |
| メッセージ名 | signature があるなら **Operation / Signal の名前**（＝クラス図と一致させる根拠） |
| 実行仕様の重なり | **長方形を重ねて**表す |
| 時間の意味 | イベント間の距離は**時間量を表さない** |
| リアルタイム制約 | **DurationConstraint / TimeConstraint** が正式にシーケンス図の要素 |

---

## 6. UML 2.0 → 2.5 で何が変わったか

**相互作用（シーケンス図）の記法・意味論に実質的な変更はほとんどない。**

UML 2.5（2015）の主眼は仕様書自体の**再編・簡素化**で、
Infrastructure と Superstructure に分かれていた仕様を1冊に統合し、記述を整理したもの。
2.5.1（2017年12月、本書）が現行版。

したがって実務上は：
- **「UML 2.5.1 準拠」と宣言し、モデル全体で用語・記法を統一する**
- 2.0 の教科書の描き方をそのまま使ってよい
- 呼称は 2.5 に揃える（「相互作用の使用（InteractionUse）」「相互作用オペランド」など）

審査基準は「**採用した表記法に従っているか**」であって版の指定は無いので、
**宣言と一貫性**が評価対象になる。

---

## 7. 入手先

- 仕様書PDF: `/home/aonuma/ダウンロード/formal-17-12-05.pdf`
- 公式: https://www.omg.org/spec/UML/2.5.1/
- 本書で主に参照した箇所: Clause 14（StateMachines）/ Clause 17（Interactions）/ Annex A（Diagrams）/ Annex D
