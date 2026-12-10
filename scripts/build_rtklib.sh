#!/usr/bin/env bash
# Fetch and build the rtklibexplorer RTKLIB console apps used by tools/ (convbin, rnx2rtkp,
# str2str, rtkrcv) into third_party/RTKLIB (gitignored). Pinned to the commit we tested with.
set -euo pipefail

COMMIT=15d83693b66fc367fccb4e0ed0abe646fd5bd549   # rtklibexplorer/RTKLIB, 2026-12-06
ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/third_party/RTKLIB"

if [ ! -d "$DEST/.git" ]; then
    mkdir -p "$ROOT/third_party"
    git clone https://github.com/rtklibexplorer/RTKLIB "$DEST"
fi
git -C "$DEST" fetch --quiet origin "$COMMIT" 2>/dev/null || true
git -C "$DEST" checkout --quiet "$COMMIT"

for app in convbin rnx2rtkp str2str rtkrcv; do
    echo "building $app"
    make -s -C "$DEST/app/consapp/$app/gcc" -j"$(nproc)" >/dev/null
done
echo "done: $DEST/app/consapp/<app>/gcc/<app>"
