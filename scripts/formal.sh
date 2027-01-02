#!/usr/bin/env bash
# Formal verification suite (SymbiYosys, YoWASP Yosys, z3). See formal/README.md.
#
# Usage:
#   scripts/formal.sh                  # every job
#   scripts/formal.sh lane host:prove  # jobs by group (lane) or group:task (host:prove)
#   scripts/formal.sh -j 2             # at most 2 jobs at a time (default 4)
#   scripts/formal.sh --list           # job table
#   FORMAL_TIMEOUT=60 scripts/formal.sh  # override every per-job timeout (seconds)
#
# Every job runs `sby -f -d .cache/formal/<group>_<task> <group>.sby <task>` in formal/<group>/
# (formal/fw/ for uart_tx and spi_master),
# with a per-job wall-clock timeout (kills the job's whole process group).
# The firmware jobs (uart_tx, spi_master) first assemble their program into
# formal/gen/<program>.vh with formal/fw/gen_fw.py.
#
# Result per job: PASS / FAIL / UNKNOWN (induction did not close) / ERROR /
# TIMEOUT. Jobs marked xfail are spec checks that currently fail on the RTL
# (documented in formal/README.md): FAIL is the expected result (XFAIL) and a
# PASS is reported as XPASS, which counts as a failure of the suite so the
# table gets updated.
#
# A job that ends in ERROR because a tool process was killed by a signal
# (YoWASP/wasmtime crashes with SIGBUS now and then on CI runners) is
# restarted, at most FORMAL_RETRIES times (default 2).
#
# Exit status: 0 only if every selected job has its expected result.
set -euo pipefail
source "$(dirname "$0")/env.sh"

JOBS_MAX=4
RETRIES=${FORMAL_RETRIES:-2}
LIST=0
SEL=()
while [ $# -gt 0 ]; do
  case "$1" in
    -j) JOBS_MAX="$2"; shift 2 ;;
    --list) LIST=1; shift ;;
    -h|--help) sed -n '2,21p' "$0"; exit 0 ;;
    -*) echo "unknown option $1" >&2; exit 64 ;;
    *) SEL+=("$1"); shift ;;
  esac
done

# group:task  expected(pass|xfail)  timeout_s
TABLE="
fifo:prove        pass   300
fifo:cover        pass   300
host:prove        pass   600
host:cover        pass   600
lane:prove        pass   600
lane:cover        pass   600
top:comb          pass   900
top:comb_cover    pass   900
top:reset         pass   900
top:reset_cover   pass   600
tdc:prove         pass   900
tdc:cover         pass   600
uart_tx:prove     pass   1500
uart_tx:cover     pass   900
spi_master:prove  pass   1500
spi_master:cover  pass   900
"

SBY=(yowasp-sby --yosys yowasp-yosys --smtbmc yowasp-yosys-smtbmc --witness yowasp-yosys-witness)
WORK="$ROOT/.cache/formal"
mkdir -p "$WORK"

names=(); expects=(); timeouts=()
while read -r name exp tmo; do
  [ -z "$name" ] && continue
  pick=0
  if [ ${#SEL[@]} -eq 0 ]; then pick=1; fi
  for s in ${SEL[@]+"${SEL[@]}"}; do
    if [ "$s" = "$name" ] || [ "$s" = "${name%%:*}" ]; then pick=1; fi
  done
  if [ -n "${FORMAL_TIMEOUT:-}" ]; then tmo=$FORMAL_TIMEOUT; fi
  if [ $pick -eq 1 ]; then names+=("$name"); expects+=("$exp"); timeouts+=("$tmo"); fi
done <<< "$TABLE"

if [ $LIST -eq 1 ]; then
  echo "$TABLE" | sed '/^$/d'
  exit 0
fi
if [ ${#names[@]} -eq 0 ]; then
  echo "formal.sh: no job matches: ${SEL[*]}" >&2
  exit 64
fi

# Firmware images for the firmware x RTL jobs.
for prog in uart_tx spi_master; do
  for n in "${names[@]}"; do
    if [ "${n%%:*}" = "$prog" ]; then
      "$PYTHON" "$ROOT/formal/fw/gen_fw.py" "$ROOT/programs/$prog.vasm" "$ROOT/formal/gen/$prog.vh"
      break
    fi
  done
done

sby_dir() {  # group -> directory holding <group>.sby
  case "$1" in
    uart_tx|spi_master) echo "$ROOT/formal/fw" ;;
    *) echo "$ROOT/formal/$1" ;;
  esac
}

# Compile yosys.wasm into the YoWASP cache once, before the parallel jobs. On a
# cold cache every process compiles it and rewrites the cache file in place
# (open "wb"), which truncates the file under processes that already mmapped it
# (SIGBUS). The retry above stays as a backstop.
yowasp-yosys -V > /dev/null

N=${#names[@]}
pids=(); starts=(); results=(); secs=(); tries=()
for ((i = 0; i < N; i++)); do pids+=(0); starts+=(0); results+=(""); secs+=(0); tries+=(0); done
next=0
running=0
t0=$(date +%s)

start_job() {
  local i=$1 name=${names[$1]}
  local grp=${name%%:*} task=${name##*:}
  local dir
  dir=$(sby_dir "$grp")
  # own process group (setpgrp), so a timeout can kill sby and its solvers
  (cd "$dir" && exec "$PYTHON" -c 'import os, sys; os.setpgrp(); os.execvp(sys.argv[1], sys.argv[1:])' \
    "${SBY[@]}" -f -d "$WORK/${grp}_${task}" "$grp.sby" "$task") \
    > "$WORK/${grp}_${task}.log" 2>&1 &
  pids[$i]=$!
  starts[$i]=$(date +%s)
  running=$((running + 1))
  echo "[$(($(date +%s) - t0))s] start $name"
}

finish_job() {
  local i=$1 status=$2 name=${names[$1]}
  results[$i]=$status
  secs[$i]=$(($(date +%s) - starts[$i]))
  running=$((running - 1))
  echo "[$(($(date +%s) - t0))s] done  $name: $status (${secs[$i]}s)"
}

while [ $next -lt $N ] || [ $running -gt 0 ]; do
  while [ $running -lt "$JOBS_MAX" ] && [ $next -lt $N ]; do
    start_job $next
    next=$((next + 1))
  done
  sleep 1
  for ((i = 0; i < N; i++)); do
    pid=${pids[$i]}
    [ "$pid" -eq 0 ] && continue
    [ -n "${results[$i]}" ] && continue
    name=${names[$i]}
    if ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null || true
      st="ERROR"
      d="$WORK/${name%%:*}_${name##*:}"
      if [ -f "$d/status" ]; then st=$(awk '{print $1; exit}' "$d/status"); fi
      if [ "$st" = "ERROR" ] && [ "${tries[$i]}" -lt "$RETRIES" ] &&
         grep -q 'returncode=-[0-9]' "$d/logfile.txt" 2>/dev/null; then
        tries[$i]=$((tries[$i] + 1))
        running=$((running - 1))
        echo "[$(($(date +%s) - t0))s] retry $name (tool killed by a signal, attempt $((tries[$i] + 1)))"
        start_job $i
        continue
      fi
      finish_job $i "$st"
    elif [ $(($(date +%s) - starts[$i])) -gt "${timeouts[$i]}" ]; then
      kill -TERM -- "-$pid" 2>/dev/null || true
      sleep 2
      kill -KILL -- "-$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
      finish_job $i "TIMEOUT"
    fi
  done
done

printf '\n%-18s %-8s %-8s %-8s %s\n' "job" "expect" "result" "time" "verdict"
fails=0
for ((i = 0; i < N; i++)); do
  r=${results[$i]}
  if [ "${expects[$i]}" = "xfail" ]; then
    case "$r" in
      FAIL) v="XFAIL (known RTL/spec deviation)" ;;
      PASS) v="XPASS (update formal.sh/README)"; fails=$((fails + 1)) ;;
      *) v="BAD"; fails=$((fails + 1)) ;;
    esac
  else
    if [ "$r" = "PASS" ]; then v="ok"; else v="BAD"; fails=$((fails + 1)); fi
  fi
  printf '%-18s %-8s %-8s %-8s %s\n' "${names[$i]}" "${expects[$i]}" "$r" "${secs[$i]}s" "$v"
done
echo
echo "total wall time $(($(date +%s) - t0))s, logs in ${WORK#"$ROOT"/}/<group>_<task>.log"
if [ $fails -ne 0 ]; then
  echo "formal.sh: $fails job(s) without the expected result" >&2
  exit 1
fi
echo "formal.sh: all ${N} job(s) have the expected result"
