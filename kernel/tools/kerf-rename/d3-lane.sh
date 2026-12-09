#!/bin/bash
# d3-lane.sh [report folder] - rewrites a tree from before D3 (each object's own Make; Operations' object factories and
# Kerf.Modeling's topology factories gone; MakeFace & co. given verb names) as D3 rewrote Kerf, so that merging D3 (or taking
# 0.11.0) afterwards meets its code in D3's names. Run from the tree's worktree, on a tree that builds, before merging D3:
#
#   bash <(git show rename/d3:kernel/tools/kerf-rename/d3-lane.sh)     # report into kerf-tools/work/d3-lane-<branch>-<time>
#
# Swarf, Bento or any repository other than Kerf's: KERF names a Kerf checkout that holds D3 (its tables and this tool
# are read from there; the current repository needs no Kerf branch), D3_REF the commit in it (by default
# rename/d3; after the merge, integration/offline or the release's tag), SOLUTION the solution to rewrite:
#
#   KERF=../kerf D3_REF=v0.11.0 SOLUTION=Swarf.slnx bash ../kerf/kernel/tools/kerf-rename/d3-lane.sh
#
# The earlier 0.11.0 lanes run first, in order, on a tree from before them: R1's, ANG's and R2's (r2-lane.sh; the README's
# "Lanes"). This one expects their names: Swarf's main is still on Kerf 0.8.0, so it takes all four.
#
# DRY_RUN=1 reports what each step would change and writes nothing.
#
# SOLUTION names another solution (Swarf's, Bento's) than Kerf.slnx; SLOT (default the machine's slot.sh, when it exists) is
# sourced and its `slot` run before each dotnet command, with DOTNET_GCHeapHardLimit set, as the machine's rule says.
# RESTORE_ARGS are given to the restore (a --configfile naming a scratch feed).
# 1. apply-tsv with D3's rename rows (the 0.11.0.tsv member rows marked D3: MakeFace -> FillOutline, MakeHull ->
#    ConvexHull, MakeRegions -> FindRegions, MakeMeshSolids -> MeshToSolids), first, while the tree compiles.
# 2. rewrite-twins with D3's public table (0.11.0-factories.tsv) on all but Kerf.Modeling's code: Operations.MakeX(...) as X.Make(...),
#    each topology factory as its public route (the kernel's call it made, or the object whose constructor makes it),
#    Wire.Combine as Operations.ConnectEdges, Vertex.CommonVertex as FindCommonVertex. Calls whose route the table can't
#    write (a clockwise arc, a face with holes, a tapered or swept solid…) are listed as hand work: the routes are in
#    D3's changelog fragment and decision 52003.
# 3. rewrite-twins with D3's internal table (docs/name-map/renames/0.11.0-factories-internal.tsv) on Kerf.Modeling's own code
#    alone, where Kerf's tree has it: a lane's new Kerf.Modeling code calls the deleted factories' shared code
#    (ShapeBuilders) or the helpers they fronted, so the objects keep building the same shapes. Not for Swarf or Bento.
# In another repository (SOLUTION set) step 2 runs before step 1, on a tree that builds on the packages before D3 (R1's,
# ANG's, R2's and A1b-K's lanes and hand work done). Kerf's members are metadata there, so step 1's verbs (MakeFace as
# FillOutline) break the calls against the packages before D3, and the factories table, bound after them, missed what
# those calls held (SWA, 9 December 2026: 14 Swarf sites); the table runs first, and apply-tsv after it (it binds a
# broken call by its candidates).
# The tree doesn't compile after it (D3's merge brings X.Make, ConnectEdges, FindCommonVertex, ShapeBuilders and the verbs).
# Then merge D3 as the README's "A lane, Swarf or Bento before D3" says, build with warnings as errors, do the hand work the
# reports list, and run `kerf-rename strip-casts`: R2's casts round a typed shape's Moved/Located are redundant since D3.
set -eu
top="$(git rev-parse --show-toplevel)"
cd "$top"
kerf="$(cd "${KERF:-$top}" && pwd)"                                    # the Kerf checkout D3 is read from
d3=${D3_REF:-rename/d3}
git -C "$kerf" rev-parse --verify --quiet "$d3^{commit}" > /dev/null \
  || { echo "No commit $d3 in the Kerf checkout $kerf: set KERF (a Kerf checkout) and D3_REF"; exit 1; }
dry=${DRY_RUN:+--dry-run}
solution=${SOLUTION:-Kerf.slnx}
branch="$(git rev-parse --abbrev-ref HEAD)"
[ "$branch" = HEAD ] && branch="$(git rev-parse --short HEAD)"
common="$(cd "$(git -C "$kerf" rev-parse --git-common-dir)/../.." && pwd)"
out="${1:-$common/kerf-tools/work/d3-lane-${branch//\//-}-$(date +%Y%m%d-%H%M%S)}"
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

git -C "$kerf" show "$d3:docs/name-map/renames/0.11.0-factories.tsv" > "$out/factories.tsv"
git -C "$kerf" show "$d3:docs/name-map/renames/0.11.0-factories-internal.tsv" > "$out/factories-internal.tsv"
{ printf 'kind\told\tnew\tnote\n'
  git -C "$kerf" show "$d3:docs/name-map/renames/0.11.0.tsv" | tr -d '\r' | awk -F'\t' '$4 ~ / D3$/ && $1=="member"'; } > "$out/d3-renames.tsv"
echo "D3's rename rows: $(($(wc -l < "$out/d3-renames.tsv") - 1))"

# The tool from D3's branch (it has the tables' alternatives and the project filters), with the props it builds by
tool="$out/kerf-rename-src"; rm -rf "$tool"; mkdir -p "$tool"
git -C "$kerf" archive "$d3" global.json .editorconfig kernel/Directory.Build.props kernel/tools/kerf-rename | tar -x -C "$tool"
run dotnet build "$tool/kernel/tools/kerf-rename" -c Release -nodeReuse:false -p:NuGetAudit=false > "$out/tool-build.log" \
  || { echo "The tool did not build: $out/tool-build.log"; exit 1; }
dll="$(ls "$tool"/kernel/tools/kerf-rename/bin/Release/net10.0/kerf-rename.dll)"
# shellcheck disable=SC2086
run dotnet restore "$solution" -nodeReuse:false -p:NuGetAudit=false ${RESTORE_ARGS:-} > "$out/restore.log" \
  || { echo "The solution did not restore: $out/restore.log"; exit 1; }

if [ "$solution" = Kerf.slnx ]; then
  run dotnet "$dll" apply-tsv --solution "$solution" --tsv "$out/d3-renames.tsv" --map "$out/d3.map" \
    --assembly Kerf.Modeling --verify $dry --report "$out/renames-report.txt"
  # The public table first, bound on a tree that compiles; then Kerf.Modeling's own (after which it doesn't)
  run dotnet "$dll" rewrite-twins --solution "$solution" --table "$out/factories.tsv" --skip-project Kerf.Modeling \
    $dry --report "$out/factories-report.txt"
  if [ -f modeling/src/Kerf.Modeling/Kerf.Modeling.csproj ]; then
    run dotnet "$dll" rewrite-twins --solution "$solution" --table "$out/factories-internal.tsv" --only-project Kerf.Modeling \
      $dry --report "$out/internal-report.txt"
  fi
else
  # The table on the tree that builds, then the verbs
  run dotnet "$dll" rewrite-twins --solution "$solution" --table "$out/factories.tsv" $dry --report "$out/factories-report.txt"
  run dotnet "$dll" apply-tsv --solution "$solution" --tsv "$out/d3-renames.tsv" --map "$out/d3.map" \
    --assembly Kerf.Modeling $dry --report "$out/renames-report.txt"
fi
echo "Reports: $out/renames-report.txt, $out/internal-report.txt (Kerf's tree) and $out/factories-report.txt (hand work at the end)"
echo "Hand work beyond the reports: D3's PR body lists it for Swarf (export strings naming the old functions, and"
echo "BuiltIn.Holes' switch on the old factories); the routes are in D3's changelog fragment and decision 52003."
echo "After D3's merge (or on 0.11.0's packages): build, do the hand work, and run kerf-rename strip-casts (README)."
