#!/bin/bash
# scan.sh: after a lane's recipe (a1bk-lane.py), lists each Kerf.Result used as a plain value (RSCAN1): boxed, compared,
# formatted, discarded or made from a value, which the build passes. Usage, from the repository's root:
#   kernel/tools/kerf-rename/resultscan/scan.sh [solution or project, default Kerf.slnx] [output, default resultscan.txt] [dotnet build arguments...]
# Warnings aren't errors for this build (its findings are warnings: Swarf builds with warnings as errors, SWA 9 December
# 2026), and no build server is left behind. Further arguments go to the build (--no-restore, a --configfile's restore
# done first, -p:...).
# It builds the analyzer, then the target once more with it added, into the usual output folders (a full rebuild, so
# every file is read), and writes one line per finding: file:line: [what] source line. Nothing found is an empty file.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
target="${1:-Kerf.slnx}"
out="${2:-resultscan.txt}"
shift $(( $# < 2 ? $# : 2 ))
export MSBUILDDISABLENODEREUSE=1
dotnet build "$here/resultscan.csproj" -c Release -nologo -nodeReuse:false -v q > /dev/null
log="$(mktemp)"
dotnet build "$target" -c Release -nologo -nodeReuse:false --no-incremental -p:TreatWarningsAsErrors=false \
  -p:CustomAfterMicrosoftCommonTargets="$here/scan.targets" "$@" > "$log" 2>&1 || true
# warning lines: path(line,col): warning RSCAN1: message [project]
grep -o '[^ ]*([0-9]*,[0-9]*): warning RSCAN1: [^[]*' "$log" | sort -u | while IFS= read -r line; do
  file="${line%%(*}"
  rest="${line#*(}"
  num="${rest%%,*}"
  what="${line#*RSCAN1: }"
  what="${what% }"
  src="$(sed -n "${num}p" "$file" 2>/dev/null | sed 's/^[[:space:]]*//' | tr -d '\r')"
  echo "$file:$num: [$what] $src"
done > "$out"
rm -f "$log"
echo "$(wc -l < "$out") found, in $out"
