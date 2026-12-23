#!/usr/bin/env bash
set -eo pipefail
case "${1:-}" in --mapping) exit 2 ;; esac
exec bash "$(dirname "$0")/start_guarded.sh" "$@"
