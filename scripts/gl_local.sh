#!/usr/bin/env bash
# Run the cocotb regression on the locally synthesized netlist (GATES=local):
# runs/local/synth.v + IHP cell models from pdk/verilog, Icarus.
#
# Usage:
#   scripts/gl_local.sh                       # all default test modules
#   scripts/gl_local.sh test,test_host        # named subset (COCOTB_TEST_MODULES)
#   GL_NETLIST=path/to/net.v scripts/gl_local.sh
#   SYNTH=1 scripts/gl_local.sh               # run scripts/synth.sh first
#
# Exit status: non-zero if the netlist is missing, compilation fails, or any
# test fails (cocotb's results.xml check).
set -euo pipefail
source "$(dirname "$0")/env.sh"

if [ "${SYNTH:-0}" = "1" ]; then
  "$ROOT/scripts/synth.sh"
fi

NETLIST="${GL_NETLIST:-$ROOT/runs/local/synth.v}"
if [ ! -f "$NETLIST" ]; then
  echo "gl_local: $NETLIST not found; run scripts/synth.sh first (or SYNTH=1)" >&2
  exit 1
fi

MODULES_ARG=()
if [ $# -ge 1 ] && [ -n "$1" ]; then
  MODULES_ARG=("COCOTB_TEST_MODULES=$1")
fi

cd "$ROOT/test"
# Separate build dir and results file so RTL results are not overwritten.
make -B GATES=local GL_NETLIST="$NETLIST" SIM_BUILD=sim_build/gl_local \
  COCOTB_RESULTS_FILE=results_gl_local.xml ${MODULES_ARG[@]+"${MODULES_ARG[@]}"}
