# shellcheck shell=bash
# Common environment for scripts/*.sh. Source it, don't run it.
# Keeps every cache and temp file inside the project (.cache/), uses the
# project venv, and defines ROOT.

# Locate this file in bash and zsh (BASH_SOURCE is empty when zsh sources it;
# eval keeps the zsh-only syntax away from the bash parser).
if [ -n "${BASH_VERSION:-}" ]; then
  _vn_src="${BASH_SOURCE[0]}"
elif [ -n "${ZSH_VERSION:-}" ]; then
  eval '_vn_src="${(%):-%x}"'
else
  _vn_src="$0"
fi
ROOT="$(cd "$(dirname "$_vn_src")/.." && pwd)"
unset _vn_src
# Never create caches outside the project: refuse if ROOT is not the project.
if [ ! -f "$ROOT/info.yaml" ] || [ ! -d "$ROOT/scripts" ]; then
  echo "env.sh: could not locate the project root (got '$ROOT')" >&2
  return 1 2>/dev/null || exit 1
fi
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
