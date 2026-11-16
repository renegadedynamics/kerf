#!/bin/bash
# quiet-release.sh [--no-bench] [--only <file>] [--against <run>] [--corpus-baseline <file>] [label]
# On a quiet machine (no helpers, nothing else building): the full Draw-lite corpus and the release bench on the
# checkout holding this script, compared with the last release's (the last line of docs/benchmarks/releases.txt: its
# <run>.corpus.txt and <run>.tsv). Results go to $KERF_WORK/quiet-<label>/ (tools/merge/README.md; the label is the
# date by default). About 25 minutes: corpus ~9, bench ~15. The bench exits 1 when it flags a regression; read bench.log.
#   --no-bench               the corpus alone, without the timed bench
#   --only <file>            the corpus cases a file names (KERF_CORPUS_ONLY: case ids, or groups and grids ending in
#                            a slash), compared with the baseline's lines for them
#   --against <run>          the bench run to compare with: a name in docs/benchmarks (2026-11-16-016afa914) or a .tsv
#   --corpus-baseline <file> the corpus statuses to compare with, in place of <run>.corpus.txt
# OCCT_SOURCE_DIR and OCCT_TESTDATA_DIR, if set, are passed to the build in place of kernel/.deps's folders.
S="$(cd "$(dirname "$0")" && pwd)"
top="$(git -C "$S" rev-parse --show-toplevel)" || exit 1
main="$(dirname "$(git -C "$S" rev-parse --path-format=absolute --git-common-dir)")"
W="${KERF_WORK:-$(dirname "$main")/kerf-work}"
B="$top/kernel/docs/benchmarks"
here="$PWD"
abs() { case "$1" in /*|[A-Za-z]:[\\/]*) printf '%s' "$1" ;; *) printf '%s/%s' "$here" "$1" ;; esac; }
win() { if command -v cygpath > /dev/null; then cygpath -w "$1"; else printf '%s' "$1"; fi; }
bench=1; only=; against=; cbase=
while [ $# -gt 0 ]; do
  case "$1" in
    --no-bench) bench=0 ;;
    --only) only="$(abs "$2")"; shift ;;
    --against) against="$2"; shift ;;
    --corpus-baseline) cbase="$(abs "$2")"; shift ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    -*) echo "unknown option $1"; exit 2 ;;
    *) break ;;
  esac
  shift
done
# the run to compare with: the last release's, or the one given
if [ -z "$against" ]; then
  against="$(grep -v '^#' "$B/releases.txt" | tr -d '\r' | awk 'NF >= 2 { r = $2 } END { print r }')"
fi
if [ -f "$against" ]; then tsv="$(abs "$against")"; elif [ -f "$B/${against%.tsv}.tsv" ]; then tsv="$B/${against%.tsv}.tsv"; else echo "Stopping: no bench run $against"; exit 2; fi
run="$(basename "${tsv%.tsv}")"
cbase="${cbase:-$(dirname "$tsv")/$run.corpus.txt}"
[ -f "$cbase" ] || { echo "Stopping: no corpus baseline $cbase (give --corpus-baseline)"; exit 2; }
[ -z "$only" ] || [ -f "$only" ] || { echo "Stopping: no file $only"; exit 2; }
Q="$W/quiet-${1:-$(date +%Y%m%d)}"; mkdir -p "$Q" || exit 1
cd "$top" || exit 1
echo "start $(date +%H:%M) at $(git log --oneline -1 | cut -c1-60), against $run" | tee "$Q/run.log"

props=()
[ -n "${OCCT_SOURCE_DIR:-}" ] && props+=("-p:OcctSourceDir=$OCCT_SOURCE_DIR")
[ -n "${OCCT_TESTDATA_DIR:-}" ] && props+=("-p:OcctTestDataDir=$OCCT_TESTDATA_DIR")
if [ -n "$only" ]; then export KERF_CORPUS_ONLY="$(win "$only")"; else unset KERF_CORPUS_ONLY; fi
KERF_CORPUS_FULL=1 dotnet test kernel/tests/Kerf.Kernel.DrawLite.Tests -c Release -nologo ${props[@]+"${props[@]}"} --filter "FullyQualifiedName~DrawCorpusTests" --logger "console;verbosity=detailed" > "$Q/corpus.log" 2>&1
echo "corpus exit $? at $(date +%H:%M)" | tee -a "$Q/run.log"
tr -d '\r' < "$Q/corpus.log" | grep -E "^\s+[a-z0-9_]+/[^ ]+/[^ ]+: [A-Z]" | sed 's/^ *//' | LC_ALL=C sort -u > "$Q/corpus.txt"
# the baseline's lines, for the cases --only names if it's given
tr -d '\r' < "$cbase" | if [ -n "$only" ]; then
  awk -F': ' 'NR == FNR { sub(/\r$/, ""); if ($0 == "") next; if ($0 ~ /\/$/) p[++n] = $0; else id[$0] = 1; next }
              ($1 in id) { print; next } { for (i = 1; i <= n; i++) if (index($1, p[i]) == 1) { print; next } }' "$only" -
else cat; fi | LC_ALL=C sort -u > "$Q/baseline.txt"
diff "$Q/baseline.txt" "$Q/corpus.txt" | grep -E '^[<>]' > "$Q/corpus-diff.txt"
echo "corpus lines $(wc -l < "$Q/corpus.txt") (baseline $(wc -l < "$Q/baseline.txt")), diff lines vs $run $(wc -l < "$Q/corpus-diff.txt")" | tee -a "$Q/run.log"

if [ $bench = 1 ]; then
  ps=powershell; command -v powershell > /dev/null || ps=pwsh
  (cd kernel && "$ps" -NoProfile -ExecutionPolicy Bypass -File tools/bench.ps1 -Out "$(win "$Q/main")" -Compare "$(win "$tsv")" > "$Q/bench.log" 2>&1)
  echo "bench exit $? at $(date +%H:%M)" | tee -a "$Q/run.log"
else
  echo "bench skipped (--no-bench)" | tee -a "$Q/run.log"
fi
echo "end $(date +%H:%M)" | tee -a "$Q/run.log"
