#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
if [ ! -f build/libsdr_linux.so ]; then
  ./build.sh
fi
exec python3 server.py "$@"
