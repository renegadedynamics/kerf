#!/bin/bash
# The stacked PRs' tip ($KERF_WORK/wt-stack, made by stack-prs.sh; README.md): build, then every suite in Release.
# By default all test projects at once (dotnet test on the solution runs them in parallel): about 10 minutes, the same
# tests as the serial way. SERIAL=1 runs them one after another on 2 threads each (about 40 minutes), for when helpers
# share the machine. Oracle never gets DOTNET_PROCESSOR_COUNT (its distance tests split work by processor count).
# STACK=<folder> runs them in another worktree instead.
S="$(cd "$(dirname "$0")" && pwd)"
main="$(dirname "$(git -C "$S" rev-parse --path-format=absolute --git-common-dir)")" || exit 1
W="${KERF_WORK:-$(dirname "$main")/kerf-work}"
cd "${STACK:-$W/wt-stack}" || exit 1
echo "at $(git log --oneline -1 | cut -c1-70), $(git status --short | wc -l) changed, start $(date +%H:%M)"
if [ "${SERIAL:-0}" = 1 ]; then
  dotnet build Kerf.slnx -c Release -nologo -v q -m:1 2>&1 | grep -E ' error |rror\(s\)' | sort -u | head -5
  for t in Foundation ModelingData ModelingAlgorithms PublicApi DataExchange Reliability DrawLite Oracle; do
    echo "== $t $(date +%H:%M)"
    dotnet test kernel/tests/Kerf.Kernel.$t.Tests -c Release --no-build -nologo -m:1 -- RunConfiguration.MaxCpuCount=2 2>&1 | grep -E '^\s*Failed |Passed!|Failed!|Total tests|error' | head -20
  done
  for t in modeling/tests/Kerf.Modeling.Tests sketching/tests/Kerf.Sketching.Tests; do
    echo "== ${t##*/} $(date +%H:%M)"
    dotnet test $t -c Release --no-build -nologo -m:1 -- RunConfiguration.MaxCpuCount=2 2>&1 | grep -E '^\s*Failed |Passed!|Failed!|Total tests|error' | head -20
  done
else
  unset DOTNET_PROCESSOR_COUNT
  dotnet build Kerf.slnx -c Release -nologo -v q 2>&1 | grep -E ' error |rror\(s\)' | sort -u | head -5
  echo "== all suites at once $(date +%H:%M)"
  dotnet test Kerf.slnx -c Release --no-build -nologo 2>&1 | grep -E '^\s*Failed |Passed!|Failed!|Total tests|error' | head -40
fi
n=$(dotnet sln Kerf.slnx list 2>/dev/null | grep -cE '\.Tests\.csproj')
echo "test projects in the solution: $n (expect 10)"
echo "end $(date +%H:%M)"
