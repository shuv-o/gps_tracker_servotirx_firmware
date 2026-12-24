#!/usr/bin/env bash
# Host test of the AT channel reader (src/drivers/at_channel.cpp) with a scripted modem:
# multi-line USSD answers, broken and oversized ones, log privacy. ASan + UBSan.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
mkdir -p "$HERE/build"
"${CXX:-c++}" -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=all \
  -I"$HERE/stubs" -I"$ROOT/src" "$ROOT/src/drivers/at_channel.cpp" "$HERE/test_at.cpp" -o "$HERE/build/test_at"
"$HERE/build/test_at"
