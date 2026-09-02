mkfile_path := $(dir $(lastword $(MAKEFILE_LIST)))
SRCLANG = c++

# アプリ本体だけをオブジェクト化する（external/ の SPIKE ドライバ実装は含めない）。
# ファイル名が Button.cpp / Clock.cpp などで衝突すると、同じ .o が二重リンクされる。
APP_CPP_PATHS := $(wildcard $(mkfile_path)app.cpp) \
    $(shell find $(mkfile_path)src -name '*.cpp' -print)
APP_CPP_SRCS := $(notdir $(APP_CPP_PATHS))
APPL_CXXOBJS := $(APP_CPP_SRCS:.cpp=.o)
APPL_DIRS += $(sort $(dir $(APP_CPP_PATHS)))

# C++のコンパイルオプション
APPL_CXXFLAGS += -std=gnu++17 -O2

# TRAW 計測モード。1 にすると競技用シナリオを動かさず、
# 超音波センサの TRAW 生値だけを Bluetooth シリアルへ吐くアプリになる（src/Probe/TrawProbe.hpp）。
# ここの既定値を 1 に書き換えるか、`TRAW_PROBE=1 make build` で切り替える。
TRAW_PROBE ?= 0
APPL_CXXFLAGS += -DTRAW_PROBE=$(TRAW_PROBE)

# 自作ヘッダのパス
INCLUDES += \
    -I$(mkfile_path)src \
    -I$(mkfile_path)src/Calculation \
    -I$(mkfile_path)src/Control \
    -I$(mkfile_path)src/Device \
    -I$(mkfile_path)src/Driving \
    -I$(mkfile_path)src/Judgement \
    -I$(mkfile_path)src/Probe \
    -I$(mkfile_path)src/Scenario \
    -I$(mkfile_path)src/Scene
