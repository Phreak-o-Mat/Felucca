#!/bin/sh
# SPDX-License-Identifier: MIT
# Copyright (C) 2026 Phreak-o-Mat
# STAB on the host: the Felucca-Engines tables, tests/stab_render.c, WAVs of every preset in build/stab;
# then the same under ASan/UBSan (no memory error, no undefined behaviour). Run from the repo root.
set -e
cd "$(dirname "$0")/.."
mkdir -p build/stab
python3 firmware/engines/tools/gen_engine_tables.py build/stab/fe_tables.h
${CC:-cc} -O2 -std=gnu99 -Wall -Wextra -Wno-unused-function -Wno-unused-parameter -Ibuild/stab \
    -o build/stab/stab_render tests/stab_render.c -lm
build/stab/stab_render build/stab
${CC:-cc} -O1 -g -std=gnu99 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer \
    -Wno-unused-function -Ibuild/stab -o build/stab/stab_render_san tests/stab_render.c -lm
mkdir -p build/stab/san
build/stab/stab_render_san build/stab/san > /dev/null
echo "ok: ASan/UBSan clean"
