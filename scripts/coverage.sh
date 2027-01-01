#!/usr/bin/env bash
# ISA functional coverage: runs test_isa.py's random lockstep test (DUT vs ISS,
# coverage sampled from the ISS, test/coverage/isa_cov.py) and prints the report.
#
# Usage:
#   scripts/coverage.sh                      # ISA_GEN=v2, N=50, 2000 cycles, seed 1
#   scripts/coverage.sh -n 400 -c 4000 -s 7  # N programs, cycles per program, seed
#   scripts/coverage.sh --gen v1             # original generator (baseline)
#   scripts/coverage.sh --long               # ISA_LONG=1 defaults (N=400, 4000 cycles)
#   scripts/coverage.sh --iss-only           # no DUT: ISS-only estimate in ~seconds
#   scripts/coverage.sh --min 99             # fail if coverage < 99 % (ISA_COV_MIN)
#
# Output: test/sim_build/coverage/isa_random_<gen>.{json,md} (iss_<gen>.* with
# --iss-only); the summary table is printed at the end.
# Exit status: non-zero if a lockstep program fails or coverage < --min.
set -euo pipefail
source "$(dirname "$0")/env.sh"

N=""; CYCLES=""; SEED=1; GEN=v2; LONG=0; ISS_ONLY=0; MIN=""
while [ $# -gt 0 ]; do
  case "$1" in
    -n) N="$2"; shift 2 ;;
    -c) CYCLES="$2"; shift 2 ;;
    -s) SEED="$2"; shift 2 ;;
    --gen) GEN="$2"; shift 2 ;;
    --long) LONG=1; shift ;;
    --iss-only) ISS_ONLY=1; shift ;;
    --min) MIN="$2"; shift 2 ;;
    -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
    *) echo "coverage.sh: unknown option $1" >&2; exit 2 ;;
  esac
done
if [ "$LONG" = "1" ]; then
  N="${N:-400}"; CYCLES="${CYCLES:-4000}"
fi
N="${N:-50}"; CYCLES="${CYCLES:-2000}"
OUT="$ROOT/test/sim_build/coverage"

cd "$ROOT/test"
if [ "$ISS_ONLY" = "1" ]; then
  exec "$PYTHON" coverage/iss_run.py --gen "$GEN" --seed "$SEED" -n "$N" --cycles "$CYCLES" --out "$OUT"
fi

ARGS=(SIM_BUILD=sim_build/coverage_run COCOTB_RESULTS_FILE="$ROOT/test/sim_build/coverage_run.xml"
      COCOTB_TEST_MODULES=test_isa COCOTB_TEST_FILTER=test_isa_random
      ISA_GEN="$GEN" ISA_SEED="$SEED" ISA_RANDOM_N="$N" ISA_RANDOM_CYCLES="$CYCLES")
if [ -n "$MIN" ]; then
  ARGS+=(ISA_COV_MIN="$MIN")
fi
status=0
rm -f "$OUT/isa_random_$GEN.json"
make "${ARGS[@]}" > sim_build/coverage_run.log 2>&1 || status=$?
if [ ! -f "$OUT/isa_random_$GEN.json" ]; then
  tail -30 sim_build/coverage_run.log >&2
  echo "coverage.sh: no report written (see test/sim_build/coverage_run.log)" >&2
  exit 1
fi
"$PYTHON" - "$OUT/isa_random_$GEN.json" <<'EOF'
import json, sys
s = json.load(open(sys.argv[1]))
m = s["meta"]
print(f"ISA coverage (DUT lockstep): gen={m['gen']} seed={m['seed']} N={m['N']} "
      f"cycles={m['cycles']} failed programs={m['failed']} generation={m.get('gen_s', '?')} s "
      f"lockstep={m['wall_s']} s")
print(f"{'group':<14}{'covered':>9}{'reach':>7}  missing")
for g, r in s["groups"].items():
    print(f"{g:<14}{r['covered']:>9}{r['reachable']:>7}  {', '.join(r['missing'])}")
print(f"TOTAL {s['covered']}/{s['reachable']} = {s['percent']} %  "
      f"(unreachable by construction: {', '.join(s['unreachable'])})")
EOF
echo "report: $OUT/isa_random_$GEN.md   log: $ROOT/test/sim_build/coverage_run.log"
exit $status
