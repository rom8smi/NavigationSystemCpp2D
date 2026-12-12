#!/bin/sh
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

if command -v nproc >/dev/null 2>&1; then
    CPUS="$(nproc)"
elif command -v sysctl >/dev/null 2>&1; then
    CPUS="$(sysctl -n hw.ncpu)"
else
    CPUS="4"
fi

scons -f SConstruct_headless target=release -j"$CPUS" "$@"
