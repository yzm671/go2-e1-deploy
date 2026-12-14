#!/usr/bin/env bash
# No hardware topics. Only start the two loopback executables.
set -euo pipefail
ulimit -c 0
sim=$(cd "$(dirname "$0")" && pwd)
build=$(realpath "$1")
bundle=$(realpath "$2")
out=$(realpath "$3")
mode=${4:-nominal}
[[ $mode == nominal || $mode == faults ]] || exit 2
cd "$bundle"
echo '1608070fbd090110d8434198a33d818339d801d81142275045f53567c764d03c  exported/policy.onnx
4c7d6870730b8eec504678eb7deaa727c1c9fbc9622224eb4e76e79e236091a7  params/deploy.yaml' | sha256sum -c -
exec 9>"$build/sim.lock"
flock -n 9 || { echo "Loopback test already active"; exit 1; }
"$build/go2_loopback" "$sim/../config/config.yaml" "$bundle" > "$out/$mode.ctrl.log" 2>&1 &
pid=$!
cleanup() {
    kill -TERM "$pid" 2>/dev/null || true
    wait "$pid" || true
}
trap cleanup EXIT
timeout 58 "$build/go2_mj" "$bundle/sim/flat.xml" "$out/$mode.csv" "$mode" > "$out/$mode.mj.log" 2>&1 || {
    cat "$out/$mode.ctrl.log" "$out/$mode.mj.log"
    exit 1
}
kill -TERM "$pid"
wait "$pid"
trap - EXIT
cat "$out/$mode.ctrl.log" "$out/$mode.mj.log"
