#!/usr/bin/env bash
# Run a single AutoTest case in an isolated namespace with no external routes.
set -euo pipefail
if (( $# < 2 )); then
    echo "Usage: $0 SITL_BINARY NEW_OUTPUT_DIR [--profile board] [--seed 67] [--stress nominal]" >&2
    exit 2
fi
here=$(dirname "$(realpath "$0")")
binary=$(realpath "$1")
test -x "$binary"
mkdir -- "$2"
out=$(realpath "$2")
shift 2
cc -std=gnu11 -Wall -Wextra -O3 "$here/physics.c" -lm -o "$out/physics"
sha256sum "$binary" "$here/physics.c" "$here/guard90.gdmb" "$here/spectra.npz" > "$out/inputs.sha256"
bwrap --unshare-user --unshare-net --unshare-pid --unshare-ipc --die-with-parent --new-session \
    --ro-bind / / --dev /dev --proc /proc --tmpfs /run --bind "$out" "$out" --chdir "$out" \
    --clearenv --setenv HOME "$out" --setenv TMPDIR "$out" --setenv LC_ALL C.UTF-8 \
    --setenv PATH "$PATH" --setenv PYTHONDONTWRITEBYTECODE 1 --setenv OPENBLAS_NUM_THREADS 1 \
    --setenv OUTER "$(readlink /proc/self/ns/net)" \
    -- timeout 240 python3 -u "$here/fly.py" "$binary" "$@" 2>&1 | tee "$out/run.log"
case " $* " in
    *" --throttle "*) python3 "$here/stops.py" "$out/$(cat "$out/logpath.txt")" ;;
    *) python3 "$here/score.py" "$out" ;;
esac
