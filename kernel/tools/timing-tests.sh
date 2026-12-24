#!/bin/bash
# timing-tests.sh [--no-build] [<out folder>]
# The tests that only time things ([TimingFact] or [TimingTheory], with [Trait("Category", "Timing")]), which every other
# run skips (decision 71003): on a quiet machine, before a release, one after another, in Release. Prints their figures
# and keeps each project's log in the out folder ($KERF_WORK/timings-<date> by default; tools/merge/README.md). Exits 1
# if one fails, or if the number of test methods run isn't the number marked in the source. About 3 minutes with the build.
S="$(cd "$(dirname "$0")" && pwd)"
top="$(git -C "$S" rev-parse --show-toplevel)" || exit 1
main="$(dirname "$(git -C "$S" rev-parse --path-format=absolute --git-common-dir)")"
build=1; out=
for a in "$@"; do
  case "$a" in
    --no-build) build=0 ;;
    -h|--help) sed -n '2,7p' "$0"; exit 0 ;;
    -*) echo "unknown option $a"; exit 2 ;;
    *) out="$a" ;;
  esac
done
out="${out:-${KERF_WORK:-$(dirname "$main")/kerf-work}/timings-$(date +%Y%m%d)}"
mkdir -p "$out" && out="$(cd "$out" && pwd)" || exit 1
cd "$top" || exit 1
export KERF_TIMINGS=1
bad=0; seen=0
# the test projects whose own files mark such a test
marks() { git grep -hE '^\s*\[Timing(Fact|Theory)\]' -- "$1/*.cs" | wc -l; }
while read -r project; do
  marked=$(marks "$project"); [ "$marked" -gt 0 ] || continue
  seen=$((seen+marked)); name="$(basename "$project")"
  if [ $build = 1 ]; then
    dotnet build "$project" -c Release -nologo -v q > "$out/$name.build.log" 2>&1 || { echo "$name: BUILD FAILED ($out/$name.build.log)"; bad=1; continue; }
  fi
  dotnet test "$project" -c Release --no-build -nologo --filter "Category=Timing" --logger "console;verbosity=detailed" \
    -- xUnit.MaxParallelThreads=1 > "$out/$name.log" 2>&1 || { echo "$name: FAILED"; bad=1; }
  tr -d '\r' < "$out/$name.log" | grep -vE '^\[xUnit|^Test run for|^VSTest|^Starting test|^A total of|^\s*Standard Output|^\s*$'
  ran=$(tr -d '\r' < "$out/$name.log" | grep -E '^  (Passed|Failed) ' | sed -E 's/^  (Passed|Failed) //; s/[ (].*//' | sort -u | wc -l)
  [ "$ran" = "$marked" ] || { echo "$name: $ran timing tests ran, $marked are marked (each needs [Trait(\"Category\", \"Timing\")] too)"; bad=1; }
done < <(git ls-files '*.Tests.csproj' | xargs -n1 dirname)
[ $seen -gt 0 ] || { echo "no timing test found"; bad=1; }
[ $bad = 0 ] && echo "$seen timing tests ran; logs in $out"
exit $bad
