#!/usr/bin/env bash
# X-initialisation robustness: run cocotb tests with every flop starting at
# all-0, all-1 and random values (several seeds). A design that relies on a
# flop without reset passes some modes and fails others.
#
# Usage:
#   scripts/xinit.sh                          # tests: $XINIT_TESTS or the Makefile default list
#   scripts/xinit.sh test_host,test_regs      # named test modules
#   scripts/xinit.sh --seeds "1 2 3 4" test_host
#   scripts/xinit.sh --src "a.v b.v" --pythonpath DIR --out DIR TESTS   # scratch designs
#
# Method (chosen after trying the options):
#   1. Yosys (YoWASP) turns the RTL into a flat *generic* netlist
#      (synth -flatten -nofsm, no liberty mapping). Flops become plain
#      always-blocks without initial values. Initial values written in the RTL
#      (`reg r = 0`, init attributes) do not exist on silicon, so they are
#      listed and removed. -nofsm: FSM recoding does not change reset
#      behaviour, and Yosys 0.72's fsm_extract crashes on the current RTL.
#   2. Verilator 5 (cocotb 2.1 supports >= 5.036) compiles tb.v + that
#      netlist with --x-initial unique --x-assign unique. Every variable
#      without an initialiser then gets its start value at runtime from
#      +verilator+rand+reset+{0,1,2} (2 = random, seeded by +verilator+seed+N).
#      One build, many runs.
#   Why not Icarus: it is 4-state, so an unreset flop is X, and `if (x)` /
#   case on X silently takes one branch (X-optimism); a test can pass on X.
#   Concrete 0/1/random values are what silicon does. Icarus has no switch to
#   start regs at random 0/1 values, and a Yosys pass would only add init
#   values the same way Verilator's runtime reset already does.
#   Hand-instantiated IHP cells use zero-delay models (scripts/xinit_cells.v).
#   Limits: TDC fine codes are meaningless (zero delay). The ring oscillator's
#   nand2 gets a 25 ns delay so an enabled ring oscillates instead of failing
#   to settle (also before reset, when its enable flop may start at 1).
#
# Results: test/results_<outdir name>_<mode>.xml (default results_xinit_<mode>.xml), summary on stdout. Exit 1 if any run
# fails or produces no results.
set -euo pipefail
source "$(dirname "$0")/env.sh"

TOP="$TOP_MODULE"
OUT="$ROOT/runs/local/xinit"
SEEDS="1 2 3"
SRC=""
EXTRA_PY=""
TESTS="${XINIT_TESTS:-}"
while [ $# -gt 0 ]; do
  case "$1" in
    --src) SRC="$2"; shift 2 ;;
    --top) TOP="$2"; shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    --seeds) SEEDS="$2"; shift 2 ;;
    --pythonpath) EXTRA_PY="$(cd "$2" && pwd)"; shift 2 ;;
    -h|--help) sed -n '2,40p' "$0"; exit 0 ;;
    -*) echo "unknown option $1" >&2; exit 64 ;;
    *) TESTS="$1"; shift ;;
  esac
done
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
if [ -z "$SRC" ]; then
  SRC="$("$PYTHON" "$ROOT/scripts/info_sources.py" --abs --oneline)"
else
  ABS=""
  for f in $SRC; do ABS="$ABS $(cd "$(dirname "$f")" && pwd)/$(basename "$f")"; done
  SRC="$ABS"
fi
TAG="$(basename "$OUT")"
rm -f "$OUT/generic.v" "$OUT/yosys_generic.log" "$OUT/init_wires.txt"

echo "xinit: generic netlist of $TOP -> $OUT/generic.v"
cat > "$OUT/generic.ys" <<EOF
read_liberty -lib $LIB_TYP
read_verilog -sv -DSYNTHESIS -I$ROOT/src $SRC
hierarchy -check -top $TOP
synth -flatten -nofsm -top $TOP
select -write $OUT/init_wires.txt a:init
setattr -unset init
opt_clean
write_verilog -noattr $OUT/generic.v
EOF
yowasp-yosys -q -l "$OUT/yosys_generic.log" -s "$OUT/generic.ys" > "$OUT/yosys_generic.stdout" 2>&1 || {
  echo "xinit: yosys failed, see $OUT/yosys_generic.log" >&2; grep ERROR "$OUT/yosys_generic.log" >&2 || true; exit 1; }
if [ -s "$OUT/init_wires.txt" ]; then
  echo "xinit: WARNING: RTL initial values removed (they do not exist on silicon):"
  sed 's/^/  /' "$OUT/init_wires.txt" | head -20
fi
if grep -qE '^\s*initial\b|reg .*=' "$OUT/generic.v"; then
  echo "xinit: ERROR: generic.v still contains initial values" >&2; exit 1
fi

cd "$ROOT/test"
PYP="$ROOT/test"
[ -n "$EXTRA_PY" ] && PYP="$EXTRA_PY:$PYP"
MAKE_ARGS=(SIM=verilator GATES=generic GL_NETLIST="$OUT/generic.v" SIM_BUILD="sim_build/xinit_$TAG"
  "EXTRA_COMPILE_ARGS=--x-initial unique --x-assign unique --timing -Wno-fatal -Wno-lint -Wno-style -Wno-UNOPTFLAT")
[ -n "$TESTS" ] && MAKE_ARGS+=("COCOTB_TEST_MODULES=$TESTS")

MODES=("zeros:+verilator+rand+reset+0" "ones:+verilator+rand+reset+1")
for s in $SEEDS; do MODES+=("rand$s:+verilator+rand+reset+2 +verilator+seed+$s"); done

declare -a SUMMARY
rc=0
for m in "${MODES[@]}"; do
  name="${m%%:*}"; plus="${m#*:}"
  res="results_${TAG}_$name.xml"
  rm -f "$res"
  echo "xinit: run $name ($plus)"
  PYTHONPATH="$PYP${PYTHONPATH:+:$PYTHONPATH}" make "${MAKE_ARGS[@]}" COCOTB_RESULTS_FILE="$res" \
    COCOTB_PLUSARGS="$plus" > "$OUT/run_$name.log" 2>&1 || true
  line=$("$PYTHON" - "$res" <<'PY'
import sys, xml.etree.ElementTree as ET
try:
    root = ET.parse(sys.argv[1]).getroot()
except Exception as e:
    print(f"NO RESULTS ({e.__class__.__name__})"); sys.exit(1)
cases = root.iter("testcase")
n = f = 0; failed = []
for c in cases:
    n += 1
    if c.find("failure") is not None or c.find("error") is not None:
        f += 1; failed.append(c.get("name"))
print(f"tests={n} pass={n - f} fail={f}" + (f"  failed: {', '.join(failed)}" if failed else ""))
sys.exit(1 if f or n == 0 else 0)
PY
) || rc=1
  SUMMARY+=("$(printf '%-8s %s' "$name" "$line")")
done

echo
echo "X-init summary ($TOP, tests: ${TESTS:-default})"
for l in "${SUMMARY[@]}"; do echo "  $l"; done
echo "  logs: $OUT/run_<mode>.log"
exit $rc
