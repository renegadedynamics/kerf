#!/bin/bash
# ang-lane.sh [report folder] - rewrites a lane branched after R1 but before ANG (every public angle an Angle) as ANG
# rewrote Kerf, so that merging ANG afterwards meets the lane's call sites already in Angle. Run from the lane's worktree,
# on its branch, on a tree that builds, before merging ANG:
#
#   bash <(git show rename/ang:kernel/tools/kerf-rename/ang-lane.sh)     # report into kerf-tools/work/ang-lane-<branch>-<time>
#
# 1. apply-tsv with ANG's renames (the 0.11.0.tsv rows marked ANG: arcSize -> sweepAngle, ArcSize -> SweepAngle,
#    revolutionArc -> angle, angularRange -> sweepAngle, the sketch's degrees -> angle), first, while the tree compiles.
# 2. wrap-angles with ANG's table (docs/name-map/renames/0.11.0-angles.tsv from ANG_REF, default rename/ang) and the
#    same renames (--renames: a row matches its member's or parameter's new name too), bound on the lane's tree: every
#    argument given to an angle becomes Angle.FromDegrees/FromRadians(...) in the unit it was in, every angle read as a
#    number gets .Degrees/.Radians, and Kerf.Modeling's and Sketching's own angle parameters are retyped with their
#    bodies reading the old number (rows marked retype), as ANG did. The kernel's engine callers keep the internal double
#    overloads (--internal-callers). The tree doesn't compile after it (Angle comes with ANG's merge).
# Then merge ANG as the README's "A lane branched before ANG" says: each file the lane changed three ways, its base the
# merge-base of the lane and ANG; build with warnings as errors; what's left is hand work the wrap report lists (a
# default or null given for an angle, a compound assignment, a name an Angle captures, and every
# ConstrainedSketch.WithValue(id, number), refused at run time if the constraint is an angle's).
# For another repository (Bento, Swarf): run step 2 alone, with --solution its solution and no --internal-callers.
set -eu
top="$(git rev-parse --show-toplevel)"
cd "$top"
ang=${ANG_REF:-rename/ang}
branch="$(git rev-parse --abbrev-ref HEAD)"
[ "$branch" = HEAD ] && branch="$(git rev-parse --short HEAD)"
common="$(cd "$(git rev-parse --git-common-dir)/../.." && pwd)"
out="${1:-$common/kerf-tools/work/ang-lane-${branch//\//-}-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out"
echo "Report folder: $out"

git show "$ang:docs/name-map/renames/0.11.0-angles.tsv" > "$out/angles.tsv"
{ printf 'kind\told\tnew\tnote\n'; git show "$ang:docs/name-map/renames/0.11.0.tsv" | awk -F'\t' '($1=="parameter"||$1=="member") && $4 ~ /ANG/ && $2 !~ /Sketch(Constraint|Measure)[.]Value$/'; } > "$out/renames.tsv"

# The tool from ANG's branch (it has wrap-angles), with the props it builds by
tool="$out/kerf-rename-src"; rm -rf "$tool"; mkdir -p "$tool"
git archive "$ang" global.json .editorconfig kernel/Directory.Build.props kernel/tools/kerf-rename | tar -x -C "$tool"
dotnet build "$tool/kernel/tools/kerf-rename" -c Release -nodeReuse:false -p:NuGetAudit=false > "$out/tool-build.log" \
  || { echo "The tool did not build: $out/tool-build.log"; exit 1; }
dll="$(ls "$tool"/kernel/tools/kerf-rename/bin/Release/net10.0/kerf-rename.dll)"
dotnet restore Kerf.slnx -nodeReuse:false -p:NuGetAudit=false > "$out/restore.log" \
  || { echo "The solution did not restore: $out/restore.log"; exit 1; }

dotnet "$dll" apply-tsv --solution Kerf.slnx --tsv "$out/renames.tsv" --map "$out/ang.map"   --assembly Kerf.Modeling --assembly Kerf.Sketching --verify --report "$out/rename-report.txt"
dotnet "$dll" wrap-angles --solution Kerf.slnx --table "$out/angles.tsv" --renames "$out/renames.tsv"   --internal-callers Kerf.Kernel.Foundation --internal-callers Kerf.Kernel.ModelingData   --internal-callers Kerf.Kernel.ModelingAlgorithms --internal-callers Kerf.Kernel.DataExchange   --report "$out/wrap-report.txt"
echo "Reports: $out/rename-report.txt and $out/wrap-report.txt (hand work at the end)"
