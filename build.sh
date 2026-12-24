#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

python3 gen_dsp_profiles.py generated/dsp_profiles.h
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build -j"$(nproc)"
echo "Готово: $(pwd)/build/libsdr_linux.so"
