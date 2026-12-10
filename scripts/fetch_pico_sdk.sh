#!/usr/bin/env bash
# Fetch Pico SDK 2.3.1 and its submodules into third_party/pico-sdk. Safe to re-run.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/third_party/pico-sdk"
TAG=2.3.1
if [ ! -d "$DEST/.git" ]; then
  git clone --depth 1 --branch "$TAG" https://github.com/raspberrypi/pico-sdk "$DEST"
fi
have=$(git -C "$DEST" describe --tags 2>/dev/null || echo none)
if [ "$have" != "$TAG" ]; then
  echo "third_party/pico-sdk is at '$have', expected $TAG; move it aside and re-run" >&2
  exit 1
fi
git -C "$DEST" submodule update --init --depth 1
echo "pico-sdk $TAG ready in $DEST"
