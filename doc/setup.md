# Make と Docker の導入

このリポジトリのビルドは **GNU Make + Docker** です。どちらも PATH に通したあと、Docker を起動した状態で `make build` します。

確認:

```bash
make --version
docker version
docker compose version
```

`docker version` の Server が出ないときは、Docker Desktop / デーモンが止まっています。

## Windows

### 1. Docker Desktop

1. [Docker Desktop](https://docs.docker.com/desktop/setup/install/windows-install/) を入れる
2. 起動し、WSL 2 バックエンドが有効であることを確認する
3. `docker version` で Client / Server の両方が表示されること

### 2. GNU Make（MSYS2）

PowerShell の `make` は MSYS2 の GNU Make を使います。

1. [MSYS2](https://www.msys2.org/) を入れる（既定は `C:\msys64`）
2. MSYS2 のターミナルで Make を入れる:

```bash
pacman -S --needed make
```

3. `C:\msys64\usr\bin` をユーザー PATH に追加する
4. 新しい PowerShell で `make --version` が GNU Make になること

Chocolatey の `make` や MinGW 版でも動きますが、チームでは MSYS2 を前提にしています。

### 3. 実機書き込み用（usbipd）

Windows からハブへ書くときは [usbipd-win](https://github.com/dorssel/usbipd-win) が必要です。`make upload` が `usb-setup.bat` 経由で使います。

```powershell
winget install usbipd
```

管理者権限が求められることがあります。ビルドだけなら不要です。

## Linux

GNU Make と Docker Engine（Compose V2 プラグイン込み）を入れます。

Debian / Ubuntu の例:

```bash
sudo apt update
sudo apt install -y make
```

Docker は配布パッケージより、[公式の Engine 導入](https://docs.docker.com/engine/install/) を推奨します。入れたら:

```bash
sudo usermod -aG docker "$USER"
```

一度ログアウトしてから `docker version` と `docker compose version` を確認してください。

SPIKE-RT 本体がホストにある場合は Docker なしでもビルドできます。手順は [build.md](build.md) の「ホストの SPIKE-RT」を見てください。

クローン後は `git remote -v` で `origin` が [KAIT-WHALES/whale-done](https://github.com/KAIT-WHALES/whale-done) であることを確認してください。domain-doc との取り違えは [git-remotes.md](git-remotes.md) です。
