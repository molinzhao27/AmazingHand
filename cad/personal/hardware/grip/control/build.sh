#!/bin/sh
# Nothing here opens a serial port or flashes a board. All downloads stay in .tools/, which git ignores.
#   ./build.sh setup        fetch ESP-IDF v5.5.7, its ESP32 compiler and the emulator (about 2 GB)
#   ./build.sh host         build the desktop simulator and the timing plan into .build/
#   ./build.sh fw           dry-run firmware into .build/dry
#   ./build.sh bench        live-output firmware into .build/bench. Refused until calibration.h is filled in
#   ./build.sh test         every check. Firmware checks are skipped, and say so, without setup
set -eu
cd "$(dirname "$0")"
HERE=$PWD
IDF=$HERE/.tools/esp-idf
COMMIT=90072eb93770b5edeea9fe97456a240fc71645fd   # tag v5.5.7
export IDF_TOOLS_PATH="$HERE/.tools/espressif"
export UV_PYTHON_INSTALL_DIR="$HERE/.tools/python" UV_CACHE_DIR="$HERE/.tools/uv-cache"
CXXFLAGS="-std=c++17 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all"

python_path() {
  PATH="$(dirname "$(uv python find --managed-python 3.12)"):$PATH"
  export PATH
}

idf() {
  python_path
  # shellcheck disable=SC1091
  . "$IDF/export.sh" >/dev/null
  src=$1 out=$2 bench=$3 target=$4
  idf.py -C "$src" -B "$out" -DSDKCONFIG="$out/sdkconfig" -DHAND_BENCH="$bench" "$target"
}

case "${1:-}" in
setup)
  mkdir -p .tools
  [ -d "$IDF" ] || git -c advice.detachedHead=false clone -q --depth 1 --branch v5.5.7 --recursive --shallow-submodules \
    https://github.com/espressif/esp-idf.git "$IDF"
  [ "$(git -C "$IDF" rev-parse HEAD)" = "$COMMIT" ] || { echo "ESP-IDF is not the pinned commit" >&2; exit 1; }
  uv python install -q --no-bin 3.12
  python_path
  "$IDF/install.sh" esp32
  python3 "$IDF/tools/idf_tools.py" install cmake ninja qemu-xtensa
  ;;
host)
  mkdir -p .build
  # shellcheck disable=SC2086
  c++ $CXXFLAGS -Ifirmware/main firmware/main/controller.cpp host/sim.cpp -o .build/sim & a=$!
  # shellcheck disable=SC2086
  c++ $CXXFLAGS -Ifirmware/main firmware/main/controller.cpp tests/test_controller.cpp -o .build/test_controller & b=$!
  # shellcheck disable=SC2086
  c++ $CXXFLAGS -Ifirmware/main firmware/main/controller.cpp host/plan.cpp -o .build/plan & c=$!
  wait $a; wait $b; wait $c
  ;;
fw) idf "$HERE/firmware" "$HERE/.build/dry" 0 build ;;
bench) idf "$HERE/firmware" "$HERE/.build/bench" 1 build ;;
idf) shift; idf "$@" ;;   # used by tests/test_control.py
test)
  # Three independent parts at once. Each writes only its own build folder.
  "$0" host
  python3 -W ignore::ResourceWarning tests/test_control.py -v Table Plan Simulator >.build/link.log 2>&1 & link=$!
  python3 -W ignore::ResourceWarning tests/test_control.py -v Firmware >.build/firmware.log 2>&1 & firmware=$!
  python3 -W ignore::ResourceWarning tests/test_control.py -v Variants >.build/variants.log 2>&1 & variants=$!
  bad=0
  .build/test_controller || bad=1
  wait $link || bad=1
  wait $firmware || bad=1
  wait $variants || bad=1
  cat .build/link.log .build/firmware.log .build/variants.log
  exit $bad
  ;;
*) sed -n '2,8p' "$0"; exit 2 ;;
esac
