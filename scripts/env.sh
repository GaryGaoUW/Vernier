# shellcheck shell=bash
# Common environment for scripts/*.sh. Source it, don't run it.
# Keeps every cache and temp file inside the project (.cache/), uses the
# project venv, and defines ROOT.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROOT

export CACHE_DIR="$ROOT/.cache"
export TMPDIR="$CACHE_DIR/tmp"
export XDG_CACHE_HOME="$CACHE_DIR/xdg"
export YOWASP_CACHE_DIR="$CACHE_DIR/yowasp"
export PYTHONPYCACHEPREFIX="$CACHE_DIR/pycache"
export PIP_NO_CACHE_DIR=1
export PIP_CACHE_DIR="$CACHE_DIR/pip"   # unused with NO_CACHE_DIR, belt and braces
export MPLCONFIGDIR="$CACHE_DIR/matplotlib"
export CCACHE_DIR="$CACHE_DIR/ccache"     # Verilator builds (if ccache is used)
export OBJCACHE=""                       # Verilator: no compiler cache
mkdir -p "$TMPDIR" "$XDG_CACHE_HOME" "$YOWASP_CACHE_DIR" "$PYTHONPYCACHEPREFIX"

if [ -x "$ROOT/.venv/bin/python" ]; then
  export VIRTUAL_ENV="$ROOT/.venv"
  export PATH="$ROOT/.venv/bin:$PATH"
fi
PYTHON="${PYTHON:-python3}"
export PYTHON

TOP_MODULE="tt_um_garygaouw_vernier"
LIB_TYP="$ROOT/pdk/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib"
PDK_VERILOG="$ROOT/pdk/verilog"
