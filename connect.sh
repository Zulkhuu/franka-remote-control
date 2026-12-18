#!/usr/bin/env bash
set -euo pipefail

target=${FRANKY_SSH_TARGET:-taco@172.26.137.150}
port=${FRANKY_SERVER_PORT:-18861}
socket_dir=${XDG_RUNTIME_DIR:-/tmp}/franky-jog-$(id -u)
mkdir -m 700 -p "$socket_dir"
socket=$socket_dir/ssh-$port

case ${1:-} in
    start)
        if ssh -S "$socket" -O check "$target" 2>/dev/null; then
            exit 0
        fi
        ssh -M -S "$socket" -fNT -o ExitOnForwardFailure=yes \
            -o ServerAliveInterval=5 -o ServerAliveCountMax=2 \
            -L "127.0.0.1:$port:127.0.0.1:18861" "$target"
        ;;
    status) ssh -S "$socket" -O check "$target" ;;
    stop) ssh -S "$socket" -O exit "$target" ;;
    *) printf 'Usage: %s {start|status|stop}\n' "$0" >&2; exit 2 ;;
esac
