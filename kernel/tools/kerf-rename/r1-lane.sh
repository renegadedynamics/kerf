#!/bin/bash
# r1-lane.sh [report folder] - renames a tree from before the public rename (unit R1) as R1 renamed Kerf, so that merging
# R1 (or taking 0.11.0) afterwards meets its code already renamed. Run from the tree's worktree, on its branch, on a tree
# that builds, before merging R1; then merge rename/public-r1 (or the integration branch holding it) as the tool's README
# says: each file the lane changed three ways, R1's mechanical commit the base; build, and fix what the build says (R1's
# hand work: merged types, removed members, moved codes; the report lists each name that binds differently).
#
#   bash <(git show rename/public-r1:kernel/tools/kerf-rename/r1-lane.sh)   # report into kerf-tools/work/r1-lane-<branch>-<time>
#
# Swarf, Bento or any repository other than Kerf's: KERF names a Kerf checkout that holds R1 (its table and this tool are
# read from there; the current repository needs no Kerf branch), R1_REF the commit in it (by default rename/public-r1; after
# the merge, integration/offline or the release's tag), SOLUTION the solution to rename:
#
#   KERF=../kerf R1_REF=v0.11.0 SOLUTION=Swarf.slnx bash ../kerf/kernel/tools/kerf-rename/r1-lane.sh
#
# The 0.11.0 lanes run in this order, each on a tree that builds on the packages of the unit before it (README, "Another
# repository: the order"): R1, ANG, R2, A1b-K, D3. A table read from a later commit holds the later units' rows too: this
# lane applies R1's alone (not the rows marked ANG, R2 or D3, which their lanes apply, nor NEAR's: its IsNear came after
# R2, so r2-lane.sh renames NEAR's rows in another repository, which builds on the packages after R2 and NEAR next).
#
# Another repository takes Kerf as packages, so R1's diagnostic rows (codes moved to their areas' holders, which the
# packages from before R1 don't have) stay unresolved here: build on R1's packages, then run r1-build-fixes.py with the
# build's output. The lane also lists, in the report folder, what no build sees: diagnostic codes compared as strings
# (codes.txt; old-strings.py codes) and C# held in string literals (strings.txt; old-strings.py names).
#
# DRY_RUN=1 reports what would change and writes nothing. SLOT (default the machine's slot.sh, when it exists) is sourced
# and its `slot` run before each dotnet command, with DOTNET_GCHeapHardLimit set, as the machine's rule says. RESTORE_ARGS
# are given to the restore (a --configfile naming a scratch feed).
set -eu
top="$(git rev-parse --show-toplevel)"
cd "$top"
kerf="$(cd "${KERF:-$top}" && pwd)"                                    # the Kerf checkout R1 is read from
r1=${R1_REF:-rename/public-r1}
git -C "$kerf" rev-parse --verify --quiet "$r1^{commit}" > /dev/null \
  || { echo "No commit $r1 in the Kerf checkout $kerf: set KERF (a Kerf checkout) and R1_REF"; exit 1; }
dry=${DRY_RUN:+--dry-run}
solution=${SOLUTION:-Kerf.slnx}
branch="$(git rev-parse --abbrev-ref HEAD)"
[ "$branch" = HEAD ] && branch="$(git rev-parse --short HEAD)"
# By default beside the main checkout (source/kerf -> source/kerf-tools/work), wherever this worktree is
common="$(cd "$(git -C "$kerf" rev-parse --git-common-dir)/../.." && pwd)"
out="${1:-$common/kerf-tools/work/r1-lane-${branch//\//-}-$(date +%Y%m%d-%H%M%S)}"   # one folder per run
mkdir -p "$out"
echo "Report folder: $out"

# The machine's rule: wait for a slot and cap the heap before each dotnet command
slotsh="${SLOT:-$HOME/.claude/projects/c--Users-jpdca-source-swarf/offline/win/slot.sh}"
if [ -f "$slotsh" ]; then
  # shellcheck disable=SC1090
  source "$slotsh"
else
  slot() { :; }
fi
export DOTNET_GCHeapHardLimit=${DOTNET_GCHeapHardLimit:-0x180000000}
export MSBUILDDISABLENODEREUSE=1                                       # no build server left behind
run() { slot || { echo "No slot free: stopping"; exit 1; }; "$@"; }

# R1's rows: not the later units', which their lanes apply in their turn (ANG's wrap-angles, R2's and D3's tables, and
# NEAR's renames with R2's)
git -C "$kerf" show "$r1:docs/name-map/renames/0.11.0.tsv" | tr -d '\r' | awk -F'\t' '$4 !~ /ANG|R2$|D3$|\[NEAR\]/' > "$out/0.11.0.tsv"

if [ "$kerf" = "$top" ] && [ "$solution" = Kerf.slnx ]; then
  # R1 renamed the internal exchange status bridge (Kerf.Engine.Foundation.ExchangeDiagnostics) to
  # ExchangeStatusDiagnostics by hand (ae37be5c8) before its tool run, so that the public holder Kerf.Exchange.ExchangeDiagnostics
  # could take its name: done here the same way, or the codes moved into the holder bind to the bridge
  bridge=kernel/src/Kerf.Kernel.DataExchange/Results/ExchangeDiagnostics.cs
  if [ -f "$bridge" ] && grep -q "internal static class ExchangeDiagnostics" "$bridge"; then
    git mv "$bridge" kernel/src/Kerf.Kernel.DataExchange/Results/ExchangeStatusDiagnostics.cs
    t=kernel/tests/Kerf.Kernel.DataExchange.Tests/Results/ExchangeDiagnosticsTests.cs
    [ -f "$t" ] && git mv "$t" kernel/tests/Kerf.Kernel.DataExchange.Tests/Results/ExchangeStatusDiagnosticsTests.cs
    git grep -lw ExchangeDiagnostics -- '*.cs' kernel/docs/api/diagnostics.md | xargs -r sed -i 's/\bExchangeDiagnostics\b/ExchangeStatusDiagnostics/g'
  fi
  for h in kernel/src/Kerf.Kernel.ModelingAlgorithms/Booleans/BooleanDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Construction/ConstructionDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Drawing/DrawingDiagnostics.cs \
           kernel/src/Kerf.Kernel.DataExchange/Exchange/ExchangeDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Features/FeatureDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Fillets/FilletDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Fonts/FontDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Geometry/GeometryDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Healing/HealingDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Measurement/MeasurementDiagnostics.cs \
           kernel/src/Kerf.Kernel.ModelingAlgorithms/Offsets/OffsetDiagnostics.cs; do
    if [ ! -f "$h" ]; then
      # An empty holder, as R1 made them before moving the codes in
      name="$(basename "$h" .cs)"; ns="$(git show "$r1:$h" | sed -n 's/^namespace \(.*\);/\1/p' | head -1)"
      printf '// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).\n\nnamespace %s;\n\n/// <summary>The codes of the area (unit R1).</summary>\npublic static class %s\n{\n}\n' "$ns" "$name" > "$h"
    fi
  done
fi

if [ "$kerf" = "$top" ] && grep -q 'apply-tsv' kernel/tools/kerf-rename/Program.cs; then
  proj=kernel/tools/kerf-rename
else
  # The tool from R1's commit, with the props it builds by (its framework and rules)
  tool="$out/kerf-rename-src"; rm -rf "$tool"; mkdir -p "$tool"
  git -C "$kerf" archive "$r1" global.json .editorconfig kernel/Directory.Build.props kernel/tools/kerf-rename | tar -x -C "$tool"
  proj="$tool/kernel/tools/kerf-rename"
fi
run dotnet build "$proj" -c Release -nodeReuse:false -p:NuGetAudit=false > "$out/tool-build.log" \
  || { echo "The tool did not build: $out/tool-build.log"; exit 1; }
dll="$(ls "$proj"/bin/Release/net10.0/kerf-rename.dll)"
# The tool binds the solution as it compiles: restored, or every package's name is unbound and its renames missed
# shellcheck disable=SC2086
run dotnet restore "$solution" -nodeReuse:false -p:NuGetAudit=false ${RESTORE_ARGS:-} > "$out/restore.log" \
  || { echo "The solution did not restore: $out/restore.log"; exit 1; }
renamefiles=--rename-files
[ "$solution" = Kerf.slnx ] || renamefiles=                             # another repository's files keep their names
run dotnet "$dll" apply-tsv --solution "$solution" --tsv "$out/0.11.0.tsv" --map "$out/r1.map" \
  --assembly Kerf.Kernel.Foundation --assembly Kerf.Kernel.ModelingData --assembly Kerf.Kernel.ModelingAlgorithms \
  --assembly Kerf.Kernel.DataExchange --assembly Kerf.Modeling --assembly Kerf.Sketching \
  $renamefiles --verify $dry --report "$out/report.txt"
echo "Report: $out/report.txt (the compile check's errors and the rebinding check are the hand work)"

if [ "$solution" != Kerf.slnx ]; then
  # What no build sees: codes compared as strings, and C# in string literals (listed, never changed here); the scripts
  # and tables from R1's commit, beside the report
  scripts="$out/scripts"; rm -rf "$scripts"; mkdir -p "$scripts"
  git -C "$kerf" archive "$r1" kernel/tools/kerf-rename docs/name-map/renames kernel/docs/api/public-api.txt \
    modeling/docs/public-api.txt sketching/docs/public-api.txt | tar -x -C "$scripts"
  k="$scripts/kernel/tools/kerf-rename"
  python "$k/old-strings.py" codes "$scripts/docs/name-map/renames/0.11.0.tsv" . > "$out/codes.txt"
  python "$k/old-strings.py" names "$scripts/docs/name-map/renames" . > "$out/strings.txt"
  cat <<EOF
Then, on R1's packages (the README's "Another repository"):
  1. Build, and give the build's output to: python $k/r1-build-fixes.py $out/0.11.0.tsv <build log>; build again, and
     again while it rewrites lines (diagnostic codes moved to their holders, AsShape(), Center(), the merged records)
  2. python $k/r1-fixups.py $out/0.11.0.tsv .   (IsPlanar's tests as TryGetPlane, a moved nested type's old qualifier)
  3. Codes compared as strings: read $out/codes.txt, then python $k/old-strings.py codes $out/0.11.0.tsv . --apply
     rewrites the literals that are exactly an old code; the rest are by hand
  4. R1's other hand work (R1's PR body, "For another repository"): merged option records as new X { … }, removed
     members (AsShape(), ComputeVolume(), MassProperties(…), BoundingBox's Center()), names Kerf.Measurement makes ambiguous
  5. C# held in string literals (exported code), for every unit: $out/strings.txt
EOF
fi
