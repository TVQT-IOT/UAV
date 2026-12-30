#!/usr/bin/env sh
# Requires native GCC (or CC); no radio, ESC or STM32 is accessed.
set -eu
tests=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
src=$tests/../src
out=$(mktemp -d)
trap 'rm -f "$out/flight-test.exe" "$out/nrf24-test.exe"; rmdir "$out"' EXIT

"${CC:-gcc}" -std=c99 -O2 -Wall -Wextra -Werror \
    -I"$src/app" -I"$src/bsp" -I"$src/control" -I"$src/drivers" -I"$src/radio" \
    "$tests/flight_test.c" "$src/control/ahrs.c" "$src/control/pid.c" \
    "$src/control/attitude_preview.c" "$src/control/vertical_preview.c" \
    "$src/radio/radio_link.c" -lm -o "$out/flight-test.exe"
"$out/flight-test.exe"

"${CC:-gcc}" -std=c99 -O2 -Wall -Wextra -Werror -I"$src/bsp" -I"$src/radio" \
    "$tests/nrf24_test.c" "$src/radio/nrf24.c" -o "$out/nrf24-test.exe"
"$out/nrf24-test.exe"
