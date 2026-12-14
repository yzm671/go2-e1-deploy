#!/usr/bin/env bash
# Offline E1 checks and loopback testing. This script NEVER starts go2_ctrl.
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root"
mode=${1:-check}
case "$mode" in check|sim|build|all) ;; *) echo 'usage: bash scripts/go2/prepare_e1.sh [check|sim|build|all]' >&2; exit 2;; esac
[[ $# -le 1 ]] || exit 2
go="$root/deploy/robots/go2"
bundle="$go/config/policy/e1_26700"
python=${PYTHON:-python3}
export PYTHONDONTWRITEBYTECODE=1
(cd "$bundle" && sha256sum --quiet -c SHA256SUMS)
"$python" - "$go" "$bundle" <<'PY'
from pathlib import Path
import sys
import yaml
go, bundle = map(Path, sys.argv[1:])
cfg = yaml.safe_load((go / 'config/config.yaml').read_text(encoding='utf8'))['FSM']
if (go / cfg['Velocity']['policy_dir']).resolve() != bundle.resolve():
    raise SystemExit('Go2 policy_dir does not select E1 26700')
if next(iter(cfg['_'])) != 'Passive':
    raise SystemExit('Unexpected initial state')
print(f'E1 bundle verified: {bundle}')
PY
"$python" scripts/go2/check_shadow.py "$bundle"
echo 'Offline checks passed. No physical device was opened.'
if [[ "$mode" == check ]]; then exit 0; fi

if [[ "$(uname -s)/$(uname -m)" != Linux/x86_64 ]]; then
    echo 'This C++ SDK configuration requires Linux x86_64.' >&2
    exit 1
fi
SDK=${SDK:-"$HOME/.cache/go2_sim_20261214/sdk"}
if [[ ! -f "$SDK/lib/x86_64/libunitree_sdk2.a" || ! -f "$SDK/thirdparty/lib/x86_64/libddsc.so" ]]; then
    echo 'Set SDK to the Unitree SDK2 checkout described in GO2_DEPLOY.md.' >&2
    exit 1
fi
SDK=$(realpath "$SDK")
if [[ -z "${GO2_ORT_LIBRARY:-}" ]]; then
    GO2_ORT_LIBRARY=$("$python" -c 'from pathlib import Path; import onnxruntime as o; print(Path(o.__file__).parent / "capi/libonnxruntime.so.1.22.0")')
fi
if [[ ! -f "$GO2_ORT_LIBRARY" ]]; then
    echo 'Use the onnxruntime==1.22.0 CPU wheel or set GO2_ORT_LIBRARY. See GO2_DEPLOY.md.' >&2
    exit 1
fi
ort=$(realpath "$GO2_ORT_LIBRARY")
if [[ "$mode" == sim || "$mode" == all ]]; then
    if [[ -z "${MJ:-}" ]]; then
        MJ=$("$python" -c 'import importlib.util, pathlib; p=importlib.util.find_spec("mujoco"); print(pathlib.Path(p.origin).parent if p else "")')
    fi
    if [[ -z "$MJ" || ! -f "$MJ/libmujoco.so.3.5.0" ]]; then
        echo 'Set MJ to the directory containing libmujoco.so.3.5.0 and include/.' >&2
        exit 1
    fi
    mkdir -p "$root/go2-local"
    results=$(mktemp -d "$root/go2-local/loopback.XXXXXXXX")
    echo "Loopback output: $results"
    build="$root/go2-local/build-sim"
    cmake -S "$go/sim" -B "$build" -DSDK="$SDK" -DMJ="$(realpath "$MJ")" -DGO2_ORT_LIBRARY="$ort" -DCMAKE_CXX_FLAGS="-O1 -g0"
    cmake --build "$build" --parallel 2
    (cd "$build" && ctest --output-on-failure)
    bash "$go/sim/run.sh" "$build" "$bundle" "$results" faults
    bash "$go/sim/run.sh" "$build" "$bundle" "$results" nominal
    "$python" scripts/go2/report_loopback.py "$bundle" "$results"
    echo "Loopback report: $results/sim2sim.json"
fi
if [[ "$mode" == build || "$mode" == all ]]; then
    # The Go2 config resolver expects the executable in go2/build.
    cmake -S "$go" -B "$go/build" -DSDK="$SDK" -DGO2_ORT_LIBRARY="$ort" -DCMAKE_CXX_FLAGS="-O1 -g0"
    cmake --build "$go/build" --target go2_ctrl --parallel 2
    echo "Built only: $go/build/go2_ctrl. No hardware program was started."
fi
