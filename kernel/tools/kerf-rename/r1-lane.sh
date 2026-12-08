#!/bin/bash
# r1-lane.sh [report folder] - renames a lane branched before the public rename (unit R1) as R1 renamed Kerf, so that
# merging R1 afterwards meets the lane's code already renamed. Run from the lane's worktree, on its branch, before
# merging R1; then merge rename/public-r1 (or the integration branch holding it) as the tool's README says: each file
# the lane changed three ways, R1's mechanical commit the base; build, and fix what the build says (R1's hand work:
# merged types, removed members, moved codes; the report lists each name that binds differently).
#
#   bash <(git show rename/public-r1:kernel/tools/kerf-rename/r1-lane.sh)   # report into kerf-tools/work/r1-lane-<branch>-<time>
#
# It takes R1's map from the R1 branch (git show rename/public-r1:docs/name-map/renames/0.11.0.tsv) and R1's holder
# classes, which the moves need, from the same branch; the tool itself from this branch if it has apply-tsv, else R1's.
set -eu
top="$(git rev-parse --show-toplevel)"
cd "$top"
r1=${R1_REF:-rename/public-r1}
branch="$(git rev-parse --abbrev-ref HEAD)"
[ "$branch" = HEAD ] && branch="$(git rev-parse --short HEAD)"
# By default beside the main checkout (source/kerf -> source/kerf-tools/work), wherever this worktree is
common="$(cd "$(git rev-parse --git-common-dir)/../.." && pwd)"
out="${1:-$common/kerf-tools/work/r1-lane-${branch//\//-}-$(date +%Y%m%d-%H%M%S)}"   # one folder per run
mkdir -p "$out"
echo "Report folder: $out"

# R1's map and holders
git show "$r1:docs/name-map/renames/0.11.0.tsv" > "$out/0.11.0.tsv"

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

if ! grep -q 'apply-tsv' kernel/tools/kerf-rename/Program.cs; then
  tool="$out/kerf-rename-src"; rm -rf "$tool"; mkdir -p "$tool"
  # with the props it builds by (its framework and rules)
  git archive "$r1" global.json .editorconfig kernel/Directory.Build.props kernel/tools/kerf-rename | tar -x -C "$tool"
  proj="$tool/kernel/tools/kerf-rename"
else
  proj=kernel/tools/kerf-rename
fi
dotnet build "$proj" -c Release -nodeReuse:false -p:NuGetAudit=false > "$out/tool-build.log" \
  || { echo "The tool did not build: $out/tool-build.log"; exit 1; }
dll="$(ls "$proj"/bin/Release/net10.0/kerf-rename.dll)"
# The tool binds the solution as it compiles: restored, or every package's name is unbound and its renames missed
dotnet restore Kerf.slnx -nodeReuse:false -p:NuGetAudit=false > "$out/restore.log" \
  || { echo "The solution did not restore: $out/restore.log"; exit 1; }
dotnet "$dll" apply-tsv --solution Kerf.slnx --tsv "$out/0.11.0.tsv" --map "$out/r1.map" \
  --assembly Kerf.Kernel.Foundation --assembly Kerf.Kernel.ModelingData --assembly Kerf.Kernel.ModelingAlgorithms \
  --assembly Kerf.Kernel.DataExchange --assembly Kerf.Modeling --assembly Kerf.Sketching \
  --rename-files --verify --report "$out/report.txt"
echo "Report: $out/report.txt (the compile check's errors and the rebinding check are the hand work)"
