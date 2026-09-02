# ビルドと実機書き込み

前提は [setup.md](setup.md) 済み、Docker 起動中です。どのバックエンドになったかは `make help` の「現在の実行モード」で分かります。

## コマンド

```bash
make            # make build と同じ
make build      # asp.bin を生成する
make upload     # ビルド済み asp.bin をハブへ書く
make clean      # アプリ側の生成物を消す
make clean-cache  # Docker 内の SPIKE-RT キャッシュを捨てる
make help
```

初回の `make build` はイメージと SPIKE-RT の準備のため時間がかかります。Dockerfile や `compose.yml` を変えると、次回の `make` でイメージを作り直します。強制する場合:

```bash
FORCE=1 make docker-image
```

成果物はコンテナ内の `/opt/spike-rt/sdk/workspace/asp.bin` です。

### ログ

既定は `building...` だけの簡易表示です。失敗したときはエラー行だけ出します。全文は `build.log` です。

```bash
QUIET=0 make build
BUILD_LOG=custom.log make build
```

## 実機へ書く

1. ハブの電源を切り、Bluetooth ボタンを押しながら USB 接続して DFU モードにする
2. `make upload` する

Windows / WSL では `make upload` が先に `usb-setup.bat` を実行し、usbipd でハブを WSL へ渡します。手動で bat を叩く必要はありません。素の Linux で `/dev/bus/usb` が見える環境ではこの手順はスキップされます。

アプリを変えたら先に `make build` してください。アップロード直前にビルドする場合と、USB アタッチを省略する場合:

```bash
UPLOAD_DO_BUILD=1 make upload
SKIP_USB_SETUP=1 make upload
```

キャッシュからやり直す:

```bash
make clean-cache
make build
```

## TRAW 計測モード

超音波センサの距離補正を調べるための調査用アプリです。競技用のシナリオは動かさず、pbio の TRAW（往復エコー時間の生値）だけを Bluetooth シリアルへ CSV で吐き続けます。

```bash
TRAW_PROBE=1 make build
make upload
```

書き込んだら Bluetooth シリアルで接続してください。ハブに `T` が出ている間は接続待ちです。出力は `seq,us,traw` の3列で、ターミナル側でログをファイルに保存して解析します。

```
seq,us,traw
0,0,1234
1,5012,1234
```

`traw` は `pup_device_get_values()` が返した値をそのまま出しています（単位換算もフィルタもしていません）。詳細は [`src/Probe/TrawProbe.hpp`](../src/Probe/TrawProbe.hpp) を見てください。

通常のアプリに戻すときは `TRAW_PROBE` を付けずに `make build` し直します。

コンテナに入る:

```bash
docker compose exec -it builder bash
make build
```

## ホストの SPIKE-RT（任意）

Linux / macOS で次のいずれかがあると、`make` は Docker を使わず本体を呼びます。

- `$HOME/etrobo/spike-rt`
- `$HOME/spike-rt`
- `/opt/spike-rt`

リポジトリが `sdk/workspace` の外にあっても、ワークスペースへリンクしてビルドします。`asp.bin` は `SPIKE_RT_DIR/sdk/workspace/asp.bin` です。

```bash
SPIKE_RT_DIR=$HOME/path/to/spike-rt make build
USE_DOCKER=1 make build   # Linux でも Docker を使う
USE_DOCKER=0 make build   # ホストの SPIKE-RT を強制する
```

WSL でリポジトリが `/mnt/c` など Windows ドライブ上にあるときは、既定は Docker です。ドライブ越しのコンパイルが遅いためです。
