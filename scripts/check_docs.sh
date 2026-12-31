#!/usr/bin/env bash
# Run Tiny Tapeout's info.yaml / docs/info.md checks locally, the same command
# the CI docs job runs (TinyTapeout/tt-gds-action/docs@ttihp27a):
#     ./tt/tt_tool.py --check-docs --pdk ihp-sg13cmos5l
#
# tt-support-tools is cloned into tt/ (gitignored). The docs action at
# ttihp27a uses its default tools-ref, which is `main`; override with
# TT_TOOLS_REF=<branch/tag/sha>. An existing tt/ checkout is reused as-is
# (delete tt/ or set TT_TOOLS_UPDATE=1 to refresh it).
#
# Python deps: CI installs tt/requirements.txt on Python 3.11. Those pins have
# no wheels for the project venv's Python 3.14 (cffi 1.17.1, numpy<2,
# klayout<0.30), so only the packages imported by `tt_tool.py --check-docs`
# are installed, unpinned, from binary wheels into .venv.
#
# Exit status: that of tt_tool.py (non-zero when the checks report errors).
set -euo pipefail
source "$(dirname "$0")/env.sh"

TT_TOOLS_REPO="${TT_TOOLS_REPO:-https://github.com/TinyTapeout/tt-support-tools}"
TT_TOOLS_REF="${TT_TOOLS_REF:-main}"
PDK="${PDK:-ihp-sg13cmos5l}"

cd "$ROOT"
if [ ! -d tt/.git ]; then
  git clone --depth 1 --branch "$TT_TOOLS_REF" "$TT_TOOLS_REPO" tt
elif [ "${TT_TOOLS_UPDATE:-0}" = "1" ]; then
  git -C tt fetch --depth 1 origin "$TT_TOOLS_REF"
  git -C tt checkout --detach FETCH_HEAD
fi
echo "check_docs: tt-support-tools $(git -C tt rev-parse --short HEAD) ($TT_TOOLS_REF)"

DEPS=(CairoSVG chevron gdstk GitPython klayout mistune python-frontmatter PyYAML requests pillow configupdater)
if ! "$PYTHON" -c "import cairosvg, chevron, gdstk, git, klayout.db, mistune, frontmatter, yaml, requests, PIL, configupdater" 2>/dev/null; then
  "$PYTHON" -m pip install --only-binary=:all: "${DEPS[@]}"
fi

"$PYTHON" tt/tt_tool.py --check-docs --pdk "$PDK"
