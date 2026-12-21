#!/bin/bash
set -euo pipefail

BASE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-$BASE_DIR/build}"
PICO_SDK_DIR="${PICO_SDK_PATH:-$BASE_DIR/pico-sdk}"
PICO_BOARD_NAME="waveshare_rp2040_zero"

main() {
	if [ ! -f "$PICO_SDK_DIR/pico_sdk_init.cmake" ]; then
		echo "Fetching pico-sdk v1.5.1 into $PICO_SDK_DIR..."
		git clone --depth 1 -b 1.5.1 https://github.com/raspberrypi/pico-sdk "$PICO_SDK_DIR"
		git -C "$PICO_SDK_DIR" submodule update --init --depth 1 lib/tinyusb
	fi

	# Allow pico-sdk 1.5.x internal ExternalProjects (pioasm/elf2uf2) on CMake 4.x
	export CMAKE_POLICY_VERSION_MINIMUM="${CMAKE_POLICY_VERSION_MINIMUM:-3.5}"

	cmake -B "$BUILD_DIR" -S "$BASE_DIR" \
		-DCMAKE_BUILD_TYPE=Release \
		-DPICO_SDK_PATH="$PICO_SDK_DIR" \
		-DPICO_BOARD="$PICO_BOARD_NAME"
	cmake --build "$BUILD_DIR" -j"$(nproc)"
}

main "$@"
