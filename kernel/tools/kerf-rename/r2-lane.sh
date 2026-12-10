#!/bin/bash
# r2-lane.sh [report folder] - rewrites a tree from before R2 (Kerf.Modeling's Location, Plane, Axis and RotationOrder merged
# into the kernel's Placement, Frame3D, Axis3D and EulerSequence) as R2 rewrote Kerf, so that merging R2 (or taking 0.11.0)
# afterwards meets its code in R2's names. Run from the tree's worktree, on a tree that builds, before merging R2:
#
#   bash <(git show rename/r2:kernel/tools/kerf-rename/r2-lane.sh)     # report into kerf-tools/work/r2-lane-<branch>-<time>
#
# Swarf, Bento or any repository other than Kerf's: KERF names a Kerf checkout that holds R2 (its tables and this tool
# are read from there; the current repository needs no Kerf branch), R2_REF the commit in it (by default
# rename/r2; after the merge, integration/offline or the release's tag), SOLUTION the solution to rewrite:
#
#   KERF=../kerf R2_REF=v0.11.0 SOLUTION=Swarf.slnx bash ../kerf/kernel/tools/kerf-rename/r2-lane.sh
#
# DRY_RUN=1 reports what each step would change and writes nothing.
#
# SOLUTION names another solution (Swarf's, Bento's) than Kerf.slnx; SLOT (default the machine's slot.sh, when it exists) is
# sourced and its `slot` run before each dotnet command, with DOTNET_GCHeapHardLimit set, as the machine's rule says.
# RESTORE_ARGS are given to the restore (a --configfile naming a scratch feed).
# 1. apply-tsv with R2's rename rows (the 0.11.0.tsv rows marked R2: the "Location" word, plane -> frame, location ->
#    placement, the part objects' rotation -> placement), first, while the tree compiles: they bind on its old
#    declarations, which R2 removes. The tree still compiles after it.
# 2. rewrite-twins with R2's table (docs/name-map/renames/0.11.0-twins.tsv), bound on the renamed tree: the twins'
#    constructors, presets, enum members and removed members written as the survivors' (degrees as Angle.FromDegrees),
#    every reference to a twin type (and Locations) as the survivor, WithOrientation and WithLocation, and a kernel
#    shape's Moved/Located cast back to its type. The tree doesn't compile after it (R2's merge brings the survivors').
# In another repository (SOLUTION set) the two steps run the other way round, and the tree must build on ANG's packages
# (r1-lane.sh, ang-lane.sh and their hand work done). Kerf's members are metadata there, so step 1's renames (LocationAt
# as PlacementAt, sketch.Plane as sketch.Frame) break the calls against the packages before R2, and rewrite-twins, bound
# after them, missed what those calls touched (SWA, 9 December 2026: 10 Swarf sites); rewrite-twins runs first, on the
# tree that builds, and apply-tsv after it (it binds a broken call by its candidates). There it renames NEAR's rows too.
# Then merge R2 as the README's "A lane, Swarf or Bento before R2" says: three ways, against the merge-base rewritten by this
# same script, leaving out what R2 deleted; build with warnings as errors; and do the hand work both reports list, above all
# every equality on the merged types (rounded before, exact after: IsNear is the tolerant test, PlacementComparer.Rounded keeps
# the rounding), and every test for null on a type that became a struct (`is { Plane: { } p }` matches a default frame now).
set -eu
top="$(git rev-parse --show-toplevel)"
cd "$top"
kerf="$(cd "${KERF:-$top}" && pwd)"                                    # the Kerf checkout R2 is read from
r2=${R2_REF:-rename/r2}
git -C "$kerf" rev-parse --verify --quiet "$r2^{commit}" > /dev/null \
  || { echo "No commit $r2 in the Kerf checkout $kerf: set KERF (a Kerf checkout) and R2_REF"; exit 1; }
dry=${DRY_RUN:+--dry-run}
solution=${SOLUTION:-Kerf.slnx}
branch="$(git rev-parse --abbrev-ref HEAD)"
[ "$branch" = HEAD ] && branch="$(git rev-parse --short HEAD)"
common="$(cd "$(git -C "$kerf" rev-parse --git-common-dir)/../.." && pwd)"
out="${1:-$common/kerf-tools/work/r2-lane-${branch//\//-}-$(date +%Y%m%d-%H%M%S)}"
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

git -C "$kerf" show "$r2:docs/name-map/renames/0.11.0-twins.tsv" > "$out/twins.tsv"
# R2's rename rows: types, members and parameters. Not the merges: rewrite-twins does them, Locations into PlacementList
# among them (PlacementList has Locations' constructor only after R2's merge, so renaming it now would break the build
# rewrite-twins binds on). Not the removals, IsSkew's split or WithOrientation: the twins' table writes them
{ printf 'kind\told\tnew\tnote\n'
  git -C "$kerf" show "$r2:docs/name-map/renames/0.11.0.tsv" | awk -F'\t' '$4 ~ / R2$/ && $3 != "(remove)" && $2 !~ /IsSkew|WithOrientation|ShapeExtensions.Location$/ &&
    ($1=="type" || $1=="member" || $1=="parameter")'; } > "$out/r2-renames.tsv"
if [ "$solution" != Kerf.slnx ]; then
  # NEAR's renames too (IsEqual as IsNear, decision 53001): another repository builds next on the packages after R2, A1b-K
  # and NEAR, and r1-lane.sh left them out (R1's packages have no IsNear)
  git -C "$kerf" show "$r2:docs/name-map/renames/0.11.0.tsv" | tr -d '\r' \
    | awk -F'\t' '$4 ~ /^\[NEAR\]/ && ($1=="member" || $1=="parameter")' >> "$out/r2-renames.tsv"
fi
echo "Rename rows: $(($(wc -l < "$out/r2-renames.tsv") - 1))"

# The tool from R2's branch (it has rewrite-twins), with the props it builds by
tool="$out/kerf-rename-src"; rm -rf "$tool"; mkdir -p "$tool"
git -C "$kerf" archive "$r2" global.json .editorconfig kernel/Directory.Build.props kernel/tools/kerf-rename | tar -x -C "$tool"
run dotnet build "$tool/kernel/tools/kerf-rename" -c Release -nodeReuse:false -p:NuGetAudit=false > "$out/tool-build.log" \
  || { echo "The tool did not build: $out/tool-build.log"; exit 1; }
dll="$(ls "$tool"/kernel/tools/kerf-rename/bin/Release/net10.0/kerf-rename.dll)"
# shellcheck disable=SC2086
run dotnet restore "$solution" -nodeReuse:false -p:NuGetAudit=false ${RESTORE_ARGS:-} > "$out/restore.log" \
  || { echo "The solution did not restore: $out/restore.log"; exit 1; }

if [ "$solution" = Kerf.slnx ]; then
  run dotnet "$dll" apply-tsv --solution "$solution" --tsv "$out/r2-renames.tsv" --map "$out/r2.map" \
    --assembly Kerf.Modeling --assembly Kerf.Sketching --verify $dry --report "$out/renames-report.txt"
  run dotnet "$dll" rewrite-twins --solution "$solution" --table "$out/twins.tsv" $dry --report "$out/twins-report.txt"
else
  run dotnet "$dll" rewrite-twins --solution "$solution" --table "$out/twins.tsv" $dry --report "$out/twins-report.txt"
  run dotnet "$dll" apply-tsv --solution "$solution" --tsv "$out/r2-renames.tsv" --map "$out/r2.map" \
    --assembly Kerf.Kernel.Foundation --assembly Kerf.Modeling --assembly Kerf.Sketching $dry --report "$out/renames-report.txt"
fi
echo "Reports: $out/renames-report.txt (with r2.resolution.txt) and $out/twins-report.txt (hand work at the end)"
