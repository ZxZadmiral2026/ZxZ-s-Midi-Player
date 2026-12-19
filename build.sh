#!/bin/sh
# Usage: ./build.sh            native build (Linux/macOS)
#        ./build.sh windows    cross-compile APlusMidiPlayer.exe
cd "$(dirname "$0")" && exec make "$@"
