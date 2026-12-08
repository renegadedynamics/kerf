#!/bin/bash
# r2-lane.sh [report folder] - rewrites a lane branched before R2 (Kerf.Modeling's Location, Plane, Axis and RotationOrder
# merged into the kernel's Placement, Frame3D, Axis3D and EulerSequence) as R2 rewrote Kerf, so that merging R2 afterwards
# meets the lane's call sites already in the kernel's types. Run from the lane's worktree, on its branch, on a tree that
# builds, before merging R2:
#
#   bash <(git show rename/r2:kernel/tools/kerf-rename/r2-lane.sh)     # report into kerf-tools/work/r2-lane-<branch>-<time>
#
# 1. rewrite-twins with R2's table (docs/name-map/renames/0.11.0-twins.tsv from R2_REF, default rename/r2), bound on the
#    lane's tree: the twins' constructors, presets, enum members and removed members written as the survivors' (with their
#    degrees as Angle.FromDegrees), every reference to a twin type as the survivor, and a kernel shape's Moved/Located cast
#    back to its type. The tree doesn't compile after it until R2's merge brings the survivors' members.
# 2. Nothing else runs on that tree: R2's rename rows (the "Location" word, plane -> frame, location -> placement, the part
#    objects' rotation -> placement) bind on R2's own types, so they are applied after the merge, in step 4 below.
# Then:
# 3. merge R2 as the README's "A lane branched before ANG" says (each file the lane changed, three ways, its base the
#    merge-base of the lane and R2);
# 4. on the merged tree, which builds but for the vocabulary: apply-tsv with R2's rows (written to the report folder as
#    r2-renames.tsv), then build with warnings as errors;
# 5. the hand work rewrite-twins lists: above all every equality on the merged types (rounded before, exact after: IsNear
#    or PlacementComparer.Near keeps the rounding), Location.Orientation (ToEulerAngles), the unary minus.
# For another repository (Bento, Swarf): steps 1 and 4 with --solution its solution, before and after taking 0.11.0.
set -eu
top="$(git rev-parse --show-toplevel)"
cd "$top"
r2=${R2_REF:-rename/r2}
branch="$(git rev-parse --abbrev-ref HEAD)"
[ "$branch" = HEAD ] && branch="$(git rev-parse --short HEAD)"
common="$(cd "$(git rev-parse --git-common-dir)/../.." && pwd)"
out="${1:-$common/kerf-tools/work/r2-lane-${branch//\//-}-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out"
echo "Report folder: $out"

git show "$r2:docs/name-map/renames/0.11.0-twins.tsv" > "$out/twins.tsv"
{ printf 'kind\told\tnew\tnote\n'; git show "$r2:docs/name-map/renames/0.11.0.tsv" | awk -F'\t' '($1=="type"||$1=="member"||$1=="parameter") && $4 ~ / R2$/ && $3 != "(remove)" && $2 !~ /IsSkew|WithOrientation/'; } > "$out/r2-renames.tsv"

# The tool from R2's branch (it has rewrite-twins), with the props it builds by
tool="$out/kerf-rename-src"; rm -rf "$tool"; mkdir -p "$tool"
git archive "$r2" global.json .editorconfig kernel/Directory.Build.props kernel/tools/kerf-rename | tar -x -C "$tool"
dotnet build "$tool/kernel/tools/kerf-rename" -c Release -nodeReuse:false -p:NuGetAudit=false > "$out/tool-build.log" \
  || { echo "The tool did not build: $out/tool-build.log"; exit 1; }
dll="$(ls "$tool"/kernel/tools/kerf-rename/bin/Release/net10.0/kerf-rename.dll)"
dotnet restore Kerf.slnx -nodeReuse:false -p:NuGetAudit=false > "$out/restore.log" \
  || { echo "The solution did not restore: $out/restore.log"; exit 1; }

dotnet "$dll" rewrite-twins --solution Kerf.slnx --table "$out/twins.tsv" --report "$out/twins-report.txt"
echo "Report: $out/twins-report.txt (hand work at the end). After merging R2, apply the vocabulary:"
echo "  dotnet $dll apply-tsv --solution Kerf.slnx --tsv $out/r2-renames.tsv --map $out/r2.map --assembly Kerf.Modeling --assembly Kerf.Sketching --verify --report $out/r2-renames-report.txt"
