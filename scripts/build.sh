#!/usr/bin/env bash
# Thin wrapper around the Makefile so contributors can run ./scripts/build.sh.
#
# Env vars honored (see Makefile for defaults):
#   NDK         path to android-ndk-rXX
#   API_LEVEL   Android API level for the sysroot
#   TARGET      aarch64-linux-android by default
#
# Usage:
#   ./scripts/build.sh              # build release binary
#   ./scripts/build.sh strip        # build then strip
#   ./scripts/build.sh clean        # remove build/
#   ./scripts/build.sh install-device

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

cd "$PROJECT_ROOT"
exec make "$@"
