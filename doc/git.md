# Git で開発する（初学者向け）

変更を main に直接書き込むことはできません。
**派生ブランチを作る → コミット → push → プルリクエスト（PR）** の順で進めます。

このページは「起点ブランチから派生 → staging → commit → push → PR 作成」までの手順です。
ブランチ名は `<自分の名前>/<シナリオ名 か やること>`（例: `shin/sonar-distance`）、
コミットメッセージは **やったことだけ** を日本語で書きます（例: `超音波センサの距離取得を追加`）。
リモートは `origin` だけを使います。

この命名・書き方は初学者向けです。AI エージェントと慣れた開発者は
[Conventional Commits](../AGENTS.md#コミットメッセージ)（`feat:` / `fix:` など）に従ってください。

---

## 0. 全体像

```
main（最新）
 └ git switch -c shin/xxx   派生ブランチを作る
    ├ ファイルを編集
    ├ git add <file>        staging（コミットに含める変更を選ぶ）
    ├ git commit            スナップショットを1つ作る（何度でも）
    ├ git push -u origin …  origin に派生ブランチを上げる
    └ ブラウザで PR を作る   main への PR → レビュー → マージ
```

main への直接 push はリポジトリのルールセットで拒否されます（[5](#5-main-には直接-push-できない重要)）。

---

## 1. 起点ブランチを最新にする

派生元（ふつうは `main`）に切り替えて、`origin` の最新を取り込みます。

```bash
git switch main
git pull origin main
```

- `git status` で `nothing to commit, working tree clean` を確認してから進めます。
- 編集途中のものが `main` に残っているとこの `pull` が失敗します。その場合は先に派生ブランチへ退避してください（[困ったとき](#困ったとき)）。
- `main` ではなく別のブランチを起点にしたいときは、そのブランチ名で同じことをします。

## 2. 派生ブランチを作る

```bash
git switch -c shin/sonar-distance
```

- `-c` は「新しいブランチを作って切り替える」。いまいるブランチが起点になります。
- 名前は `<自分の名前>/<シナリオ名 か やること>` にします（例: `shin/sonar-distance`、`shin/sumo`）。誰のブランチか一目で分かります。
- 1 ブランチ＝1 まとまりの変更。別のことを始めるときは `main` に戻って別のブランチを作ります。

## 3. 編集して staging する

ファイルを編集したあと、コミットに入れる変更を `git add` で選びます（これが staging）。

```bash
git status            # どのファイルが変わったか
git add src/Plans/Sumo.cpp doc/git.md
git diff --staged     # これからコミットする内容を確認
```

- 全部入れるなら `git add -A`。ただし関係ないファイルまで混ざっていないか `git status` で必ず見ます。
- `asp.bin` や `build.log` などの生成物はコミットしません（`.gitignore` 済みのはず。出てきたら add しない）。

## 4. コミットする

```bash
git commit -m "超音波センサの距離取得を追加"
```

- メッセージは **やったことだけ** を日本語で 1 行（例: `超音波センサの距離取得を追加`、`ライントレースのゲインを調整`）。名前は付けません（誰のコミットかは Git が記録します）。
- 1 コミット＝説明できる 1 単位。作業の区切りごとに何度でもコミットしてかまいません。
- 直前のコミットメッセージを直すだけなら `git commit --amend`（まだ push していないとき）。
- 慣れてきたら [Conventional Commits](../AGENTS.md#コミットメッセージ)（`feat:` / `fix:` など）に移行します。AI エージェントと上級者はこちらを使います。

## 5. main には直接 push できない（重要）

このリポジトリは `main` にルールセット（ブランチ保護）を設定しています。
`main` にいるまま `git push` すると、次のように拒否されます。

```
! [remote rejected] main -> main (protected branch hook declined)
error: failed to push some refs to 'github.com:KAIT-WHALES/whale-done.git'
```

- `main` へ入る変更は **必ず PR 経由**。直接 push・force push はできません。
- もし `main` で編集してしまっても、[困ったとき](#困ったとき) の手順で派生ブランチに移せます。
- だからこの手順書どおり、先に派生ブランチを作ってから作業します。

## 6. 派生ブランチを push する

```bash
git push -u origin shin/sonar-distance
```

- `-u`（`--set-upstream`）は最初の 1 回だけ。以降はそのブランチで `git push` だけで通ります。
- push 先は `origin` のみ（[AGENTS.md](../AGENTS.md#git-リモート)）。

## 7. PR を作る（ブラウザ）

`git push` のあと、ターミナルの出力に PR 作成用の URL が表示されます。

```
remote: Create a pull request for 'shin/sonar-distance' on GitHub by visiting:
remote:      https://github.com/KAIT-WHALES/whale-done/pull/new/shin/sonar-distance
```

この URL を開きます。表示されないときは GitHub の
[whale-done](https://github.com/KAIT-WHALES/whale-done) を開くと、push 直後は
黄色い「Compare & pull request」ボタンが出るので、それを押します。

- base が `main`、compare が自分のブランチ（`shin/sonar-distance`）になっていることを確認します。
- 「Create pull request」を押して完成です。

**PR に書くこと**

- 何を・なぜ変えたか（1〜3 行で十分）

### （上級者向け）GitHub CLI（`gh`）を使う場合

`gh` を入れている人は、ブラウザを開かずコマンドでも作れます。

```bash
gh pr create --base main --fill
```

`--fill` は直近のコミットからタイトルと本文を埋めます。`--web` を付けると上記のブラウザ画面が開きます。

## 8. (任意)レビューとマージのあと

PR がマージされたら、ローカルを片付けます。

```bash
git switch main
git pull origin main
git branch -d shin/sonar-distance      # マージ済みブランチを消す
```

- レビューで修正を求められたら、同じブランチで編集 → `git add` → `git commit` → `git push`。PR は自動で更新されます。
- マージは GitHub 上で行います（Squash 推奨。チームの運用に合わせてください）。

---

## 困ったとき

**`main` で編集してしまった（まだ commit していない）**
変更を持ったまま派生ブランチへ移せます。

```bash
git switch -c shin/oops     # いまの変更ごと新しいブランチへ
# ここで add / commit / push
```

**`main` で commit までしてしまった**

```bash
git switch -c shin/oops         # コミットごと退避
git switch main
git reset --hard origin/main   # main を origin と同じ状態に戻す（未 push が前提）
```

**`git pull` で「Your local changes would be overwritten」と出た**
コミットしていない変更が邪魔をしています。派生ブランチを作ってそこで commit するか、
一時退避したいなら `git stash` → `git pull` → `git stash pop`。

**push したら「rejected（non-fast-forward）」と出た**
リモートのブランチが進んでいます。`git pull --rebase origin <ブランチ名>` で取り込んでから push し直します。

**コンフリクトが出た**
`git status` が対象ファイルを教えてくれます。ファイル内の `<<<<<<<` / `=======` / `>>>>>>>` を手で直し、
`git add` して `git rebase --continue`（または `git commit`）。分からなければ止めて相談してください。
