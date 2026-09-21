.DEFAULT_GOAL := build

# SPIKE-RT の img 名。etrobo workspace に同名ディレクトリが増えないよう、クローンしたフォルダ名を使う
APP_IMG ?= $(notdir $(abspath $(CURDIR)))
export APP_IMG
DOCKER_IMAGE ?= etrobo-basic-builder:latest
IMAGE_STAMP ?= .docker-image-stamp
FORCE ?= 0
UPLOAD_DO_BUILD ?= 0
SKIP_USB_SETUP ?= 0
PARAMS_PORT ?= 8765
RALLY_PORT ?= 8766
# 8766 は ETラリーのゲート配置GUI（別ブランチの make rally）が使う予定なので空けてある
CALIB_PORT ?= 8767

# ---------------------------------------------------------------------------
# 実行バックエンド
#   Windows / WSL+Windowsドライブ : Docker（SPIKE-RT は Linux 用 SDK）
#   Linux / macOS + ホストの SPIKE-RT : 本体を直接使う
#   USE_DOCKER=0|1 で上書き可能
# ---------------------------------------------------------------------------
IN_DOCKER := $(shell [ -f /.dockerenv ] && echo 1 || echo 0)
UNAME_S := $(strip $(shell uname -s 2>/dev/null))
IS_UNIX := $(if $(filter Linux Darwin,$(UNAME_S)),1,0)

ifeq ($(IS_UNIX),1)
  ON_WIN_MOUNT := $(shell echo "$(CURDIR)" | grep -Eq '^/mnt/[a-zA-Z](/|$$)' && echo 1 || echo 0)
  IS_WSL := $(shell uname -r 2>/dev/null | grep -qi microsoft && echo 1 || echo 0)
else
  ON_WIN_MOUNT := 0
  IS_WSL := 0
endif

# MSYS は Docker Desktop の docker ラッパーを優先して compose が壊れるため .exe を使う
ifeq ($(IS_UNIX),0)
  DOCKER ?= docker.exe
  # MSYS は cmd.exe /c の /c を C:\ に変換し、対話プロンプトが開いてしまう
  CMD_C = cmd.exe //c
else
  DOCKER ?= docker
  CMD_C = cmd.exe /c
endif
DOCKER_COMPOSE ?= $(DOCKER) compose

# Windows / WSL は usbipd で USB を渡す。コンテナ内と素の Linux では不要。
ifeq ($(IN_DOCKER),1)
  NEED_USB_SETUP := 0
else ifneq ($(SKIP_USB_SETUP),0)
  NEED_USB_SETUP := 0
else ifeq ($(IS_UNIX),0)
  NEED_USB_SETUP := 1
else ifeq ($(IS_WSL),1)
  NEED_USB_SETUP := 1
else
  NEED_USB_SETUP := 0
endif

SPIKE_RT_DIR_DETECTED := $(shell \
	for d in "$$HOME/etrobo/spike-rt" "$$HOME/spike-rt" /opt/spike-rt; do \
		if [ -d "$$d/sdk/workspace" ]; then printf '%s' "$$d"; exit 0; fi; \
	done)

ifeq ($(origin USE_DOCKER), undefined)
  ifeq ($(IN_DOCKER),1)
    USE_DOCKER := 0
  else ifeq ($(IS_UNIX)$(ON_WIN_MOUNT),10)
    ifneq ($(SPIKE_RT_DIR_DETECTED),)
      USE_DOCKER := 0
    else
      USE_DOCKER := 1
    endif
  else
    USE_DOCKER := 1
  endif
endif

ifeq ($(origin SPIKE_RT_DIR), undefined)
  ifeq ($(USE_DOCKER),0)
    ifneq ($(SPIKE_RT_DIR_DETECTED),)
      SPIKE_RT_DIR := $(SPIKE_RT_DIR_DETECTED)
    endif
  endif
endif
SPIKE_RT_DIR ?= /opt/spike-rt

SPIKE_WORKSPACE_DIR ?= $(SPIKE_RT_DIR)/sdk/workspace
PROJECT_SRC ?= $(SPIKE_WORKSPACE_DIR)/$(APP_IMG)
FAST_APP := .$(APP_IMG)-fast
FAST_DIR := $(SPIKE_WORKSPACE_DIR)/$(FAST_APP)

ifeq ($(IN_DOCKER),1)
  BUILD_BACKEND := container
else ifeq ($(USE_DOCKER),0)
  BUILD_BACKEND := native
else
  BUILD_BACKEND := docker
endif

DOCKER_EXEC = $(DOCKER_COMPOSE) up -d builder >/dev/null && $(DOCKER_COMPOSE) exec -T builder
RUN_DIRECT = [ "$(IN_DOCKER)" = "1" ] || [ "$(USE_DOCKER)" = "0" ]
# 失敗時はコンパイラ行を出さず、error / fatal / No rule だけ（ヒットしなければ末尾）
SHOW_BUILD_ERRORS = echo "build failed. 全文: build.log"; grep -E 'fatal error:|: error:|undefined reference|No rule to make target' build.log || tail -n 20 build.log

.PHONY: help detail docker-image native-setup usb-setup build test params params-gen calib rally sim clean clean-cache upload sync-drivers

help:
	@echo "コマンド一覧:"
	@echo "  make build                asp.binを作る"
	@echo "  make test                 台本の仕組みをPCで動かして確かめる"
	@echo "  make params               実機で合わせる値（params/*.yml）をブラウザで調整する（走行シミュレーションつき）"
	@echo "  make calib                実機で測った誤差から補正値を計算して書き戻す"
	@echo "  make sim                  台本をPCで走らせて、区間ごとの結果を出す（SIM_ARGS=\"--plans Sumo,Goal\"）"
	@echo "  make clean                build配下と生成ヘッダを消す"
	@echo "  make upload               asp.binを実機へ書く"
	@echo ""
	@echo "現在の実行モード:"
ifeq ($(BUILD_BACKEND),native)
	@echo "  ホストの SPIKE-RT  ($(SPIKE_RT_DIR))"
else ifeq ($(BUILD_BACKEND),docker)
	@echo "  Docker  ($(DOCKER_IMAGE))"
else
	@echo "  コンテナ内  ($(SPIKE_RT_DIR))"
endif

detail:
	@echo "あまり使わないコマンド:"
	@echo "  make params-gen           params/*.yml からC++のヘッダを作り直す（build/test/simが自動で行う）"
	@echo "  make sync-drivers         ドライバAPIをdrivers/にコピーする"
	@echo "  make clean-cache          SPIKE-RTのDockerキャッシュを消す"
	@echo "  make docker-image         Dockerイメージをビルドする"
	@echo ""
	@echo "変数:"
	@echo "  FORCE=1 make docker-image 変更がなくてもDockerイメージを再構築する"
	@echo "  USE_DOCKER=0|1            0=ホストのSPIKE-RT、1=Docker（未指定時はOSと配置で自動判定）"
	@echo "  SPIKE_RT_DIR=<path>       SPIKE-RTルート（ネイティブ時は ~/etrobo/spike-rt 等を自動検出）"
	@echo "  APP_IMG=<name>            SPIKE-RT のプロジェクト名（既定: このディレクトリ名）"
	@echo "  SKIP_USB_SETUP=1          make upload 時の usb-setup.bat 自動実行を省略する"
	@echo "  PARAMS_PORT=<port>        make params のポート（既定: 8765）"
	@echo "  RALLY_PORT=<port>         make rally のポート（既定: 8766）"
	@echo "  CALIB_PORT=<port>         make calib のポート（既定: 8767）"
	@echo ""
	@echo "使い方:"
	@echo "失敗時はエラー行だけ表示する。全文は build.log"
	@echo "USE_DOCKER=1 make build          LinuxでもDockerでビルドする"
	@echo "USE_DOCKER=0 make build          ホストのSPIKE-RTでビルドする"


docker-image:
	@if $(RUN_DIRECT); then exit 0; fi; \
	if [ "$(FORCE)" = "1" ] || ! $(DOCKER) image inspect "$(DOCKER_IMAGE)" >/dev/null 2>&1; then \
		echo "Building Docker image: $(DOCKER_IMAGE)"; \
		$(DOCKER_COMPOSE) build; \
		touch "$(IMAGE_STAMP)"; \
	elif [ ! -f "$(IMAGE_STAMP)" ] || [ Dockerfile -nt "$(IMAGE_STAMP)" ] || [ compose.yml -nt "$(IMAGE_STAMP)" ] || [ .dockerignore -nt "$(IMAGE_STAMP)" ]; then \
		echo "Dockerfile/compose.yml changed. Rebuilding Docker image: $(DOCKER_IMAGE)"; \
		$(DOCKER_COMPOSE) build; \
		touch "$(IMAGE_STAMP)"; \
	fi

native-setup:
	@if [ "$(IN_DOCKER)" = "1" ] || [ "$(USE_DOCKER)" != "0" ]; then exit 0; fi; \
	if [ ! -d "$(SPIKE_RT_DIR)/sdk/workspace" ]; then \
		echo "ERROR: SPIKE-RT が見つかりません: $(SPIKE_RT_DIR)" >&2; \
		echo "  SPIKE_RT_DIR=<path> make build" >&2; \
		echo "  または USE_DOCKER=1 make build で Docker を使ってください。" >&2; \
		exit 2; \
	fi; \
	mkdir -p "$(SPIKE_WORKSPACE_DIR)"; \
	app_dest="$(SPIKE_WORKSPACE_DIR)/$(APP_IMG)"; \
	cur=$$(pwd -P); \
	if [ -e "$$app_dest" ] || [ -L "$$app_dest" ]; then \
		dest_real=$$(cd "$$app_dest" && pwd -P); \
		if [ "$$dest_real" != "$$cur" ]; then \
			if [ -L "$$app_dest" ]; then \
				ln -sfn "$$cur" "$$app_dest"; \
			else \
				echo "ERROR: $$app_dest が既に存在し、このリポジトリではありません。" >&2; \
				exit 2; \
			fi; \
		fi; \
	else \
		ln -sfn "$$cur" "$$app_dest"; \
	fi

build: docker-image native-setup params-gen
	@if [ "$(FROM_HOST)" != "1" ]; then \
		if [ "$(BUILD_BACKEND)" = "native" ]; then echo "building... (spike-rt: $(SPIKE_RT_DIR))"; \
		elif [ "$(BUILD_BACKEND)" = "docker" ]; then echo "building... (docker)"; \
		else echo "building..."; fi; \
	fi
	@if [ "$(IN_DOCKER)" = "1" ]; then \
		mkdir -p "$(FAST_DIR)"; \
		rm -rf "$(FAST_DIR)/src"; \
		rm -rf "$(FAST_DIR)/build"; \
		cp -a "$(PROJECT_SRC)/app.cpp" "$(PROJECT_SRC)/app.cdl" "$(PROJECT_SRC)/app.cfg" "$(PROJECT_SRC)/app.h" "$(PROJECT_SRC)/Makefile.inc" "$(FAST_DIR)/"; \
		cp -a "$(PROJECT_SRC)/src" "$(FAST_DIR)/"; \
		for d in $$(find "$(FAST_DIR)/build" -name '*.d' 2>/dev/null); do \
			if tr ' ' '\n' < "$$d" | sed 's/\\$$//' | grep -F "$(FAST_DIR)/" | sort -u | while read -r r; do [ -e "$$r" ] || echo missing; done | grep -q missing; then \
				rm -f "$$d" "$${d%.d}.o"; \
			fi; \
		done; \
		$(MAKE) -C $(SPIKE_WORKSPACE_DIR) img=$(FAST_APP) > build.log 2>&1 || { \
			status=$$?; $(SHOW_BUILD_ERRORS); exit $$status; \
		}; \
	elif [ "$(USE_DOCKER)" = "0" ]; then \
		$(MAKE) -C $(SPIKE_WORKSPACE_DIR) img=$(APP_IMG) > build.log 2>&1 || { \
			status=$$?; $(SHOW_BUILD_ERRORS); exit $$status; \
		}; \
	else \
		$(DOCKER_EXEC) make build FROM_HOST=1 APP_IMG=$(APP_IMG); \
	fi
	@if [ "$(FROM_HOST)" != "1" ]; then echo "Generated: $(SPIKE_WORKSPACE_DIR)/asp.bin"; fi

# 台本の実行順序と色の判定をPCのg++で動かす（実機もSPIKE-RTも要らない）
test: params-gen
	@mkdir -p build
	@g++ -std=gnu++17 -Wall -o build/test_plan test/test_plan.cpp
	@./build/test_plan
	@g++ -std=gnu++17 -Wall -o build/test_color test/test_color.cpp
	@./build/test_color
	@g++ -std=gnu++17 -Wall -o build/test_rally test/test_rally.cpp
	@./build/test_rally
	@g++ -std=gnu++17 -Wall -o build/test_rightangle test/test_rightangle.cpp
	@./build/test_rightangle
	@if python3 -c "import yaml" >/dev/null 2>&1; then \
		python3 tools/params/test_params.py 2>build/test_params.log && echo "test_params: OK" || \
			{ cat build/test_params.log; exit 1; }; \
		python3 tools/calib/test_calib.py 2>build/test_calib.log && echo "test_calib: OK" || \
			{ cat build/test_calib.log; exit 1; }; \
		python3 tools/sim/test_sim.py 2>build/test_sim.log && echo "test_sim: OK" || \
			{ cat build/test_sim.log; exit 1; }; \
	else \
		echo "test_params / test_calib / test_sim: python3 と PyYAML が揃っていないので飛ばした"; \
	fi

# 台本をPCで走らせる（実機のコードを偽のSPIKE APIでビルドし、コース画像の上で動かす。tools/sim/）
# 区間ごとの結果を表示する。地図で見るなら make params の「走行シミュレーション」。
SIM_ARGS ?=
sim:
	@python3 tools/sim/sim.py $(SIM_ARGS)

# params/*.yml（実機で合わせる値の正本）から C++ のヘッダを作り直す。
# 実機は起動時にファイルを読めないので、値は constexpr のままコンパイルする。
# 生成先は src/generated/ と tools/sim/generated/（gitには入れない）。
params-gen:
	@if python3 -c "import yaml" >/dev/null 2>&1; then \
		python3 tools/params/gen.py; \
	elif [ "$(IN_DOCKER)" = "1" ]; then \
		echo "ERROR: コンテナの中に python3 と PyYAML がありません。" >&2; \
		exit 2; \
	else \
		echo "python3 と PyYAML が揃っていないので Docker の中で params/*.yml を展開します"; \
		$(MAKE) --no-print-directory docker-image USE_DOCKER=1 && \
		$(DOCKER_EXEC) python3 tools/params/gen.py; \
	fi

# パラメータ調整GUI（params/*.yml をブラウザで編集する。tools/params/）
# python3 と PyYAML があればそれで、無ければ Docker の中で起動する（イメージに入っている）。
params:
	@if python3 -c "import yaml" >/dev/null 2>&1; then \
		python3 tools/params/params.py --port $(PARAMS_PORT); \
	else \
		echo "python3 と PyYAML が揃っていないので Docker の中で起動します"; \
		$(MAKE) --no-print-directory docker-image USE_DOCKER=1 && \
		$(DOCKER_COMPOSE) run --rm -p 127.0.0.1:$(PARAMS_PORT):$(PARAMS_PORT) builder \
			python3 tools/params/params.py --host 0.0.0.0 --port $(PARAMS_PORT) --no-browser; \
	fi

# ETラリーのゲート配置GUI（格子を押してゲートを置き、経路を計算する）
rally:
	@if python3 -c "" >/dev/null 2>&1; then \
		python3 tools/rallyroute/gui.py --port $(RALLY_PORT); \
	else \
		echo "python3 が見つからないので Docker の中で起動します"; \
		$(MAKE) --no-print-directory docker-image USE_DOCKER=1 && \
		$(DOCKER_COMPOSE) run --rm -p 127.0.0.1:$(RALLY_PORT):$(RALLY_PORT) builder \
			python3 tools/rallyroute/gui.py --host 0.0.0.0 --port $(RALLY_PORT) --no-browser; \
	fi

# 誤差のキャリブレーション（実機で測ったずれから補正値を計算して src へ書き戻す。tools/calib/）
# 測り方は doc/calibration.md。走行体側の測定は src/Plans/Calib.cpp。
calib:
	@if python3 -c "" >/dev/null 2>&1; then \
		python3 tools/calib/calib.py --port $(CALIB_PORT); \
	else \
		echo "python3 が見つからないので Docker の中で起動します"; \
		$(MAKE) --no-print-directory docker-image USE_DOCKER=1 && \
		$(DOCKER_COMPOSE) run --rm -p 127.0.0.1:$(CALIB_PORT):$(CALIB_PORT) builder \
			python3 tools/calib/calib.py --host 0.0.0.0 --port $(CALIB_PORT) --no-browser; \
	fi

clean: docker-image native-setup
	@rm -rf src/generated tools/sim/generated
	@if $(RUN_DIRECT); then \
		$(MAKE) -C $(SPIKE_WORKSPACE_DIR) clean; \
	else \
		$(DOCKER_EXEC) make clean; \
	fi

clean-cache:
	@if $(RUN_DIRECT); then \
		echo "ERROR: make clean-cache は Docker 使用時のみ実行できます。" >&2; \
		echo "ホストの SPIKE-RT を使っている場合は、$(SPIKE_RT_DIR) 側で make realclean してください。" >&2; \
		exit 2; \
	fi
	$(DOCKER_COMPOSE) down --volumes

sync-drivers: docker-image native-setup
	@echo "Extracting spike-rt drivers..."
	@if $(RUN_DIRECT); then \
		rm -rf drivers/ && cp -r "$(SPIKE_RT_DIR)/drivers/" drivers/; \
	else \
		$(DOCKER_EXEC) make sync-drivers; \
	fi
	@echo "Done: drivers/"

usb-setup:
	@if [ "$(NEED_USB_SETUP)" != "1" ]; then exit 0; fi; \
	echo "USB を WSL へアタッチしています..."; \
	if [ "$(IS_UNIX)" = "1" ] && command -v wslpath >/dev/null 2>&1; then \
		$(CMD_C) "$$(wslpath -w "$(CURDIR)/usb-setup.bat") --no-pause"; \
	else \
		$(CMD_C) "usb-setup.bat --no-pause"; \
	fi; \
	status=$$?; \
	if [ $$status -eq 0 ]; then exit 0; fi; \
	if [ $$status -eq 3 ]; then \
		echo "ERROR: LEGO ハブが PC に接続されていません。" >&2; \
		echo "USB を挿してください。書き込み時は DFU モード（電源オフ → Bluetooth ボタンを押しながら接続）が必要です。" >&2; \
		exit 2; \
	fi; \
	echo "ERROR: USB のアタッチに失敗しました (exit $$status)。usbipd と管理者権限を確認してください。" >&2; \
	exit 2

upload: docker-image native-setup usb-setup
	@if [ "$(FROM_HOST)" != "1" ]; then echo "Uploading to SPIKE..."; fi
	@if $(RUN_DIRECT); then \
		if [ ! -d /dev/bus/usb ]; then \
			echo "USBバスが見つかりません。" >&2; \
			exit 2; \
		fi; \
		usb_nodes=$$(find /dev/bus/usb -mindepth 2 -maxdepth 2 -type c | wc -l); \
		if [ "$$usb_nodes" -eq 0 ]; then \
			if [ "$(IN_DOCKER)" = "1" ]; then \
				echo "ERROR: USBデバイスノードが見つかりません。ハブ接続と DFU モードを確認してください。" >&2; \
			else \
				echo "ERROR: USBデバイスが見つかりません。ハブを接続してください。" >&2; \
			fi; \
			ls -la /dev/bus/usb >&2 || true; \
			exit 2; \
		fi; \
		echo "USB preflight: $$usb_nodes node(s) detected under /dev/bus/usb"; \
		if [ "$(UPLOAD_DO_BUILD)" = "1" ]; then \
			echo "先にビルドを行います"; \
			$(MAKE) --no-print-directory build || { \
				status=$$?; \
				echo "ERROR: buildに失敗したためuploadを中止しました。" >&2; \
				exit $$status; \
			}; \
		else \
			if [ ! -f "$(SPIKE_WORKSPACE_DIR)/asp.bin" ]; then \
				echo "ERROR: $(SPIKE_WORKSPACE_DIR)/asp.bin が見つかりません。先に make build を実行してください。" >&2; \
				exit 4; \
			fi; \
		fi; \
		upload_log=$$(mktemp); \
		$(MAKE) -C $(SPIKE_WORKSPACE_DIR) upload > $$upload_log 2>&1; \
		upload_status=$$?; \
		if grep -qi "No DFU device found" $$upload_log; then \
			echo "ERROR: DFUデバイスが見つかりません。ハブをDFUモードにして再実行してください。" >&2; \
			rm -f $$upload_log; \
			exit 3; \
		fi; \
		if [ $$upload_status -ne 0 ]; then \
			echo "ERROR: spike-rt upload に失敗しました。" >&2; \
			tail -n 80 $$upload_log >&2 || true; \
			rm -f $$upload_log; \
			exit $$upload_status; \
		else \
			echo "実機へのアップロードに成功しました。"; \
		fi; \
		rm -f $$upload_log; \
	else \
		$(DOCKER_EXEC) make upload FROM_HOST=1 APP_IMG=$(APP_IMG) UPLOAD_DO_BUILD=$(UPLOAD_DO_BUILD); \
	fi
