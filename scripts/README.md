# scripts/

All scripts source `env.sh`: they use the project venv (`.venv`) and keep every
cache and temp file under `.cache/` (TMPDIR, YoWASP, XDG, pycache, pip).
Nothing is written outside the project.

## info_sources.py

Prints `project.source_files` from `info.yaml` (stdlib only; PyYAML if present).
`test/Makefile`, `synth.sh` and `xinit.sh` use it, so `info.yaml` is the only
place the RTL file list lives. `--abs` gives absolute paths, `--oneline` a
space-separated list. Fails if the list is empty or a file is missing.

## synth.sh

Yosys (YoWASP) synthesis against `pdk/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib`:
`synth -flatten`, `dfflibmap`, `abc -liberty -D <CLOCK_PERIOD>`, `hilomap`.
Writes `runs/local/synth.v` and `runs/local/report.txt` (area, % of the
1.20817e6 µm² core, cell histogram, flops, latches, `check` on the elaborated
RTL / generic / mapped netlist, hand-instantiated `buf_1`/`dlygate` cells before
vs after). Exit 0 only if: no latches, all checks clean, every hand-instantiated
cell survives, area ≤ 50 %.

    scripts/synth.sh                 # design from info.yaml
    scripts/synth.sh --nofsm         # skip FSM recoding (Yosys 0.72 fsm_extract crash workaround)
    scripts/synth.sh --top T --out DIR file.v ...   # any design

Hand-instantiated cells whose outputs are unused are removed unless marked
`(* keep *)` (see `runs/local/scratch/hand_cells_{keep,nokeep}.v`).

## gl_local.sh

Runs the cocotb regression on `runs/local/synth.v` with the IHP cell models in
`pdk/verilog` (`make GATES=local`, results in `test/results_gl_local.xml`).

    scripts/gl_local.sh                       # default test list
    scripts/gl_local.sh test_host,test_regs   # subset
    SYNTH=1 scripts/gl_local.sh               # synthesize first

Icarus on the full mapped netlist is slow (about 1.5 min per host test).

## xinit.sh

X-initialisation robustness. Builds a Yosys generic netlist (initial values
removed), compiles it with Verilator `--x-initial unique`, and runs the tests
with flops starting all-0, all-1 and random (`--seeds`, default 1 2 3).
Results in `test/results_xinit_<mode>.xml`; exit 1 if any mode fails.
The header comment explains why Verilator and not Icarus.

    scripts/xinit.sh test_host,test_regs
    XINIT_TESTS=test_host scripts/xinit.sh --seeds "1 2 3 4 5"

Proof that it detects a missing reset (scratch designs, not in `src/`):

    scripts/xinit.sh --src runs/local/scratch/xinit_noreset.v --pythonpath runs/local/scratch \
        --out runs/local/scratch/xinit_noreset test_xinit_scratch   # zeros pass, others fail
    scripts/xinit.sh --src runs/local/scratch/xinit_reset.v --pythonpath runs/local/scratch \
        --out runs/local/scratch/xinit_reset test_xinit_scratch     # all pass

## check_docs.sh

Runs the CI docs check locally: clones TinyTapeout/tt-support-tools (`main`,
the default `tools-ref` of `tt-gds-action/docs@ttihp27a`) into `tt/` and runs
`tt/tt_tool.py --check-docs --pdk ihp-sg13cmos5l`. CI's pinned
`tt/requirements.txt` has no wheels for Python 3.14, so the script installs
only the packages that `--check-docs` imports, unpinned.

## xinit_cells.v, env.sh, synth_report.py

Helpers: zero-delay cell models for `xinit.sh`, the shared environment, and
the report/gate logic of `synth.sh`.

## sta.py

Liberty-based static timing estimate on the local netlist (`runs/local/synth.v` from
`synth.sh`). No placement: wire load is a per-fanout estimate and high-fanout nets are
modelled as buffer trees. Use it to find structural long paths before a GDS run.

    python scripts/sta.py --corner slow --top 20 --detail 3

Exit status 1 if any endpoint has negative slack.
