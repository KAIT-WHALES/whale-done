mkfile_path := $(dir $(lastword $(MAKEFILE_LIST)))
SRCLANG = c++

# プロジェクト配下(再帰)の全cppを自動でオブジェクト化する。
APP_CPP_PATHS := $(shell find $(mkfile_path) -name '*.cpp' -print)
APP_CPP_SRCS := $(notdir $(APP_CPP_PATHS))
APPL_CXXOBJS := $(APP_CPP_SRCS:.cpp=.o)
APPL_DIRS += $(sort $(dir $(APP_CPP_PATHS)))

# C++のコンパイルオプション
APPL_CXXFLAGS += -std=gnu++17 -O2

# 自作ヘッダのパス
INCLUDES += \
    -I$(mkfile_path)src \
    -I$(mkfile_path)src/Calculation \
    -I$(mkfile_path)src/Control \
    -I$(mkfile_path)src/Device \
    -I$(mkfile_path)src/Driving \
    -I$(mkfile_path)src/Judgement \
    -I$(mkfile_path)src/Scenario \
    -I$(mkfile_path)src/Scene
