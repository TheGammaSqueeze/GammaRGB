# GammaRGB - TrimUI Brick Pro U (TG4070) MCU LED driver
# Cross-compiles src/gammargb.c to an aarch64 Android binary using the NDK.

NDK        ?= /work/android-ndk-r27c
NDK_HOST   ?= linux-x86_64
API_LEVEL  ?= 33
TARGET     ?= aarch64-linux-android

TOOLCHAIN  := $(NDK)/toolchains/llvm/prebuilt/$(NDK_HOST)
CC         := $(TOOLCHAIN)/bin/$(TARGET)$(API_LEVEL)-clang
STRIP      := $(TOOLCHAIN)/bin/llvm-strip

SRC_DIR    := src
BUILD_DIR  := build

CFLAGS     ?= -march=armv8-a+crypto+simd -O3 -funroll-loops -fomit-frame-pointer \
              -flto -ffast-math -Wall -Wextra
LDFLAGS    ?= -flto
LDLIBS     ?= -lm

BIN        := $(BUILD_DIR)/gammargb
SRC        := $(SRC_DIR)/gammargb.c

.PHONY: all clean strip check-ndk install-device

all: $(BIN)

$(BIN): $(SRC) | check-ndk $(BUILD_DIR)
	$(CC) $(CFLAGS) $(LDFLAGS) $< -o $@ $(LDLIBS)

strip: $(BIN)
	$(STRIP) $(BIN)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

check-ndk:
	@if [ ! -x "$(CC)" ]; then \
	  echo "ERROR: NDK compiler not found at $(CC)"; \
	  echo "Override with: make NDK=/path/to/android-ndk-rXX"; \
	  exit 1; \
	fi

install-device: $(BIN)
	@if [ -z "$(ADB)" ]; then ADB=adb; else ADB="$(ADB)"; fi; \
	$$ADB push $(BIN) /data/local/tmp/gammargb && \
	$$ADB shell chmod 0755 /data/local/tmp/gammargb

clean:
	rm -rf $(BUILD_DIR)
