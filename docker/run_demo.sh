#!/usr/bin/env bash
# Headless demo of drake_ddp: iLQR over (hydroelastic) contact in Drake.
# Prints "[demo] RESULT: PASS|FAIL" and exits 0|1.
set -u
cd "$(dirname "$0")/.."
OUT=${DEMO_OUT:-/tmp/drake_ddp_demo}; mkdir -p "$OUT"
KINOVA=${DEMO_KINOVA:-side}
MODULI=${DEMO_MODULI:-"1e4 1e5 1e6 2e6 1e7 1e8"}
fail=0
run() {  # name, script, overrides...
  local name=$1; shift
  echo "================ [demo] $name : $* ================"
  local t0=$(date +%s)
  if timeout ${DEMO_TIMEOUT:-3600} python3 docker/run_example.py "$@" --json "$OUT/$name.json" > "$OUT/$name.log" 2>&1; then
    grep -E "Solved in|Optimal cost|SUMMARY|Warning" "$OUT/$name.log" | grep -v "^\s*$" | sort | uniq -c | sed 's/^ *1 //' | tail -8
    echo "[demo] $name OK ($(( $(date +%s)-t0 )) s wall)"
  else
    tail -20 "$OUT/$name.log"; echo "[demo] $name FAILED"; fail=1
  fi
}
python3 -c "import pydrake; print('[demo] pydrake', pydrake.__file__)"

# 1) No-contact benchmarks: iLQR vs direct transcription (Drake MathematicalProgram, SNOPT/IPOPT)
for s in pendulum cart_pole; do
  run ${s}_ilqr ${s}.py 'method="ilqr"'
  run ${s}_sqp  ${s}.py 'method="sqp"'
done
# 2) Cart-pole with a compliant wall: hydroelastic modulus sweep (paper Fig. 2)
for E in $MODULI; do run cpwall_E$E cart_pole_with_wall.py hydroelastic_modulus=$E; done
# 3) Kinova Gen3 whole-arm ball manipulation (paper Sec. IV-B)
for sc in $KINOVA; do run kinova_$sc kinova_gen3.py "scenario=\"$sc\"" "save_file=\"$OUT/$sc.npz\""; done
# 4) Mini Cheetah gait generation, 0.2 s horizon + 1 receding-horizon resolve (paper Sec. IV-A)
[ "${DEMO_SKIP_CHEETAH:-0}" = 1 ] || run mini_cheetah mini_cheetah.py dt=5e-3 num_resolves=${DEMO_CHEETAH_RESOLVES:-1}  # paper: 0.2 s = 40 steps, 100 resolves

python3 docker/summarize.py "$OUT" || fail=1
if [ $fail = 0 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
