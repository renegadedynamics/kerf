#!/bin/bash
# ang-lane.sh [report folder] - rewrites a lane branched after R1 but before ANG (every public angle an Angle) as ANG
# rewrote Kerf, so that merging ANG afterwards meets the lane's call sites already in Angle. Run from the lane's worktree,
# on its branch, on a tree that builds, before merging ANG:
#
#   bash <(git show rename/ang:kernel/tools/kerf-rename/ang-lane.sh)     # report into kerf-tools/work/ang-lane-<branch>-<time>
#
# Swarf, Bento or any repository other than Kerf's: KERF names a Kerf checkout that holds ANG (its tables and this tool are
# read from there), ANG_REF the commit in it (by default rename/ang; after the merge, integration/offline or the release's
# tag), SOLUTION the solution to rewrite, on a tree that builds on R1's packages (r1-lane.sh and its hand work done):
#
#   KERF=../kerf ANG_REF=v0.11.0 SOLUTION=Swarf.slnx bash ../kerf/kernel/tools/kerf-rename/ang-lane.sh
#
# On Kerf's tree:
# 1. apply-tsv with ANG's renames (the 0.11.0.tsv rows marked ANG: arcSize -> sweepAngle, ArcSize -> SweepAngle,
#    revolutionArc -> angle, angularRange -> sweepAngle, the sketch's degrees -> angle), first, while the tree compiles.
# 2. wrap-angles with ANG's table (docs/name-map/renames/0.11.0-angles.tsv from ANG_REF, default rename/ang) and the
#    same renames (--renames: a row matches its member's or parameter's new name too), bound on the lane's tree: every
#    argument given to an angle becomes Angle.FromDegrees/FromRadians(...) in the unit it was in, every angle read as a
#    number gets .Degrees/.Radians, and Kerf.Modeling's and Sketching's own angle parameters are retyped with their
#    bodies reading the old number (rows marked retype), as ANG did. The kernel's engine callers keep the internal double
#    overloads (--internal-callers). The tree doesn't compile after it (Angle comes with ANG's merge).
# In another repository the two steps run the other way round. Kerf's members are metadata there, so renaming a named
# argument (arcSize: as sweepAngle:) breaks the call against the packages before ANG, and wrap-angles, bound after it,
# missed the call; wrap-angles runs first, on the tree that builds, and apply-tsv after it renames the named arguments
# (it binds a broken call by its candidates). No --internal-callers there.
# Then merge ANG as the README's "A lane branched before ANG" says: each file the lane changed three ways, its base the
# merge-base of the lane and ANG; build with warnings as errors; what's left is hand work the wrap report lists (a
# default or null given for an angle, a compound assignment, a name an Angle captures, and every
# ConstrainedSketch.WithValue(id, number), refused at run time if the constraint is an angle's).
#
# DRY_RUN=1 reports what would change and writes nothing. SLOT (default the machine's slot.sh, when it exists) is sourced
# and its `slot` run before each dotnet command, with DOTNET_GCHeapHardLimit set. RESTORE_ARGS are given to the restore.
set -eu
top="$(git rev-parse --show-toplevel)"
cd "$top"
kerf="$(cd "${KERF:-$top}" && pwd)"                                    # the Kerf checkout ANG is read from
ang=${ANG_REF:-rename/ang}
git -C "$kerf" rev-parse --verify --quiet "$ang^{commit}" > /dev/null \
  || { echo "No commit $ang in the Kerf checkout $kerf: set KERF (a Kerf checkout) and ANG_REF"; exit 1; }
dry=${DRY_RUN:+--dry-run}
solution=${SOLUTION:-Kerf.slnx}
branch="$(git rev-parse --abbrev-ref HEAD)"
[ "$branch" = HEAD ] && branch="$(git rev-parse --short HEAD)"
common="$(cd "$(git -C "$kerf" rev-parse --git-common-dir)/../.." && pwd)"
out="${1:-$common/kerf-tools/work/ang-lane-${branch//\//-}-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out"
echo "Report folder: $out"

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

git -C "$kerf" show "$ang:docs/name-map/renames/0.11.0-angles.tsv" > "$out/angles.tsv"
{ printf 'kind\told\tnew\tnote\n'; git -C "$kerf" show "$ang:docs/name-map/renames/0.11.0.tsv" | tr -d '\r' | awk -F'\t' '($1=="parameter"||$1=="member") && $4 ~ /ANG/ && $2 !~ /Sketch(Constraint|Measure)[.]Value$/'; } > "$out/renames.tsv"

# The tool from ANG's commit (it has wrap-angles), with the props it builds by
tool="$out/kerf-rename-src"; rm -rf "$tool"; mkdir -p "$tool"
git -C "$kerf" archive "$ang" global.json .editorconfig kernel/Directory.Build.props kernel/tools/kerf-rename | tar -x -C "$tool"
run dotnet build "$tool/kernel/tools/kerf-rename" -c Release -nodeReuse:false -p:NuGetAudit=false > "$out/tool-build.log" \
  || { echo "The tool did not build: $out/tool-build.log"; exit 1; }
dll="$(ls "$tool"/kernel/tools/kerf-rename/bin/Release/net10.0/kerf-rename.dll)"
# shellcheck disable=SC2086
run dotnet restore "$solution" -nodeReuse:false -p:NuGetAudit=false ${RESTORE_ARGS:-} > "$out/restore.log" \
  || { echo "The solution did not restore: $out/restore.log"; exit 1; }

if [ "$solution" = Kerf.slnx ]; then
  run dotnet "$dll" apply-tsv --solution Kerf.slnx --tsv "$out/renames.tsv" --map "$out/ang.map" --assembly Kerf.Modeling \
    --assembly Kerf.Sketching --verify $dry --report "$out/rename-report.txt"
  run dotnet "$dll" wrap-angles --solution Kerf.slnx --table "$out/angles.tsv" --renames "$out/renames.tsv" \
    --internal-callers Kerf.Kernel.Foundation --internal-callers Kerf.Kernel.ModelingData \
    --internal-callers Kerf.Kernel.ModelingAlgorithms --internal-callers Kerf.Kernel.DataExchange $dry --report "$out/wrap-report.txt"
else
  run dotnet "$dll" wrap-angles --solution "$solution" --table "$out/angles.tsv" --renames "$out/renames.tsv" $dry \
    --report "$out/wrap-report.txt"
  run dotnet "$dll" apply-tsv --solution "$solution" --tsv "$out/renames.tsv" --map "$out/ang.map" --assembly Kerf.Modeling \
    --assembly Kerf.Sketching $dry --report "$out/rename-report.txt"
fi
echo "Reports: $out/rename-report.txt and $out/wrap-report.txt (hand work at the end)"
if [ "$solution" != Kerf.slnx ]; then
  cat <<EOF
Then, on ANG's packages: build, and do the hand work the wrap report lists and ANG's PR body's "For another repository"
(SketchConstraint.Value and SketchMeasure as Distance or Angle; Angle written in full where a member called Angle captures
the name; every angle in exported code as Angle.FromDegrees(…): old-strings.py can't see those).
EOF
fi
