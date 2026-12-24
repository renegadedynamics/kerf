#!/bin/bash
# full-run.sh [options] <out folder>
# Builds Kerf.slnx and runs every test project in Release, the longest cut into shares (README.md), several at once,
# then judges the run with `full-run.py check`. Exits 0 only when the judge finds it clean.
#   --shares <suite>=<n>  run a suite as n shares (repeatable; Kerf. and .Tests may be left off; default: full-run.py's)
#   --only <suite>        run and judge this suite alone (repeatable): a partial run, and its verdict says so
#   --no-build            use the Release build that is there; not clean unless full-run.sh made it of these very sources
#   --jobs <n>            test processes at once (4), each with --threads <n> xUnit threads (4)
# KERF_SLOT=<file>: a script defining a function `slot`, called before every build and test process to wait until the
# machine has room. Results: <out>/<job>.trx and .log, <out>/<suite>.list.txt (the tests the build holds), jobs.tsv,
# summary.txt and verdict.txt.
S="$(cd "$(dirname "$0")" && pwd)"
top="$(git -C "$S" rev-parse --show-toplevel)" || exit 1
build=1; jobs=4; threads=4; plan=(); only=(); out=
while [ $# -gt 0 ]; do
  case "$1" in
    --shares) plan+=(--shares "$2"); shift ;;
    --only) only+=(--only "$2"); shift ;;
    --no-build) build=0 ;;
    --jobs) jobs="$2"; shift ;;
    --threads) threads="$2"; shift ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    -*) echo "unknown option $1"; exit 2 ;;
    *) out="$1" ;;
  esac
  shift
done
[ -n "$out" ] || { echo "usage: full-run.sh [options] <out folder>"; exit 2; }
# a fresh folder: an earlier run's results must never be judged as this one's
if [ -d "$out" ] && [ -n "$(ls -A "$out")" ]; then echo "Stopping: $out isn't empty"; exit 2; fi
mkdir -p "$out" && out="$(cd "$out" && pwd)" || exit 2
if command -v cygpath > /dev/null; then out="$(cygpath -m "$out")"; fi
slot() { :; }
if [ -n "${KERF_SLOT:-}" ]; then source "$KERF_SLOT" || exit 2; fi
cd "$top" || exit 1
export KERF_TEST_TIMES="$(if command -v cygpath > /dev/null; then cygpath -m "$S"; else echo "$S"; fi)/test-times.tsv"
# time for a test process to end by itself, and mark that it did, before dotnet test kills it (0.1 s by default)
export VSTEST_TESTHOST_SHUTDOWN_TIMEOUT=60000
export MSBUILDDISABLENODEREUSE=1 KERF_GALLERY_SLOW=1 DOTNET_GCHeapHardLimit="${DOTNET_GCHeapHardLimit:-0x180000000}"
py() { python "$S/full-run.py" "$@"; }
say() { echo "$*" >> "$out/summary.txt"; }
verdict() { py check "${only[@]}" "$out" | tee "$out/verdict.txt"; exit "${PIPESTATUS[0]}"; }

# One of full-run.py's helpers: what it says and how it ends go to summary.txt, where the judge fails any that didn't exit 0
helper() { py "$@" >> "$out/summary.txt" 2>&1; local code=$?; say "helper $1 exit $code"; return $code; }

SECONDS=0
helper begin "$out" || verdict
helper plan "${plan[@]}" "${only[@]}" --threads "$threads" "$out" || verdict
if [ $build = 1 ]; then
  slot || { say "build slot timeout"; verdict; }
  dotnet build Kerf.slnx -c Release -warnaserror -nodeReuse:false -p:NuGetAudit=false -v q -nologo > "$out/build.log" 2>&1
  code=$?; say "build exit $code"
  [ $code = 0 ] || verdict
  helper built "$out"
else say "build exit 0 (not built: --no-build)"; helper unbuilt "$out"; fi
say "built at ${SECONDS}s"

# One process started at a time, so that two waiting jobs don't both take the slot they see free
start() { until mkdir "$out/.starting" 2> /dev/null; do sleep 1; done; slot; local r=$?; [ $r = 0 ] || rmdir "$out/.starting"; return $r; }
started() { sleep 5; rmdir "$out/.starting"; }
run() { # job suite project share
  local job="$1" suite="$2" project="$3" code from
  start || { say "$job slot timeout"; return; }
  started &
  from=$SECONDS
  if [ "${4%%/*}" = 1 ]; then
    dotnet test "$project" -c Release --no-build --list-tests > "$out/$suite.list.txt" 2>&1; say "$suite list exit $?"
  fi
  KERF_HOST_END="$out/$job.host" dotnet test "$project" -c Release --no-build --blame-hang-timeout 600s --blame-hang-dump-type none \
    --results-directory "$out/$job.files" --settings "$out/$job.runsettings" --logger "trx;LogFileName=$out/$job.trx" > "$out/$job.log" 2>&1
  code=$?
  say "$job exit $code from ${from}s to ${SECONDS}s $(grep -aE '^(Passed|Failed)!' "$out/$job.log" | tail -1 | tr -d '\r')"
}
worker() {
  local i=0 job suite project share rest
  while IFS=$'\t' read -r job suite project share rest <&3; do
    i=$((i+1))
    if mkdir "$out/.job-$i" 2> /dev/null; then run "$job" "$suite" "$project" "$share" 3<&-; fi
  done 3< "$out/jobs.tsv"
}
for ((w = 0; w < jobs; w++)); do worker & done
wait
rmdir "$out"/.job-*
say "DONE at ${SECONDS}s"
verdict
