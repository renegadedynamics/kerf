#!/bin/bash
# offline-pack.sh <n> [feed] [checkout]
# Packs Kerf's committed HEAD as 0.10.0-offline.<n> into a local folder feed, for Swarf to build on while GitHub is
# unavailable (from 23 November 2026). Nothing is pushed anywhere and no version in the source changes: the version is
# given on the command line, as VersionPrefix and VersionSuffix, and Kerf.Sketching's own label and dependency as
# pack-nuget.ps1 gives them (decision 2497). These packages are never a release: Kerf's releases are made by
# pack-nuget.ps1, from a tag, and published by the owner.
#   <n>        the offline build's number: 1, 2, 3… Never reuse one: NuGet keeps a version it has restored in its global
#              cache, so a second package of the same version is never seen by a machine that has the first.
#   [feed]     the folder to pack into (default /Users/jon/source/kerf-local-feed, created if missing)
#   [checkout] the Kerf checkout whose HEAD is packed (default: the one holding this script); refused with changes not
#              committed, so what is packed is what HEAD says
# Packs the six packages Kerf.Modeling and Kerf.Sketching need, each depending on the others at the same version:
# Kerf.Kernel.Foundation, .ModelingData, .ModelingAlgorithms, .DataExchange, Kerf.Modeling and Kerf.Sketching. HEAD is
# copied (git archive) into a work folder and built there, in Release, so nothing is written into the checkout. The
# packages are packed into a hidden staging folder in the feed (.staging-<n>) and read back there: each nuspec's version, and every Kerf package it
# depends on, must be this version, and each symbol package must hold its assembly's .pdb. Only then do they move into
# the feed, so a failed pack leaves the feed as it was.
# PACK_PREFIX (default 0.10.0) and PACK_LABEL (default offline) make other versions: PACK_PREFIX=0.11.0 for 0.11.0-offline.<n>,
# PACK_LABEL=swa-a for a scratch pack (0.11.0-swa-a.<n>) into a scratch feed. PACK_REV packs that commit of the checkout
# instead of HEAD: the 0.11.0 lanes of another repository build on the packages after each unit (19b1003dc after R1,
# d132ebb8c after ANG, 86cebf81a after R2, A1b-K and NEAR), which no release has (kerf-rename's README, "Another repository").
set -euo pipefail
n="${1:?usage: offline-pack.sh <n> [feed] [checkout]}"
case "$n" in ''|*[!0-9]*|0*) echo "<n> is a whole number from 1, with no leading zero (1, 2, 3…), not '$n'" >&2; exit 2 ;; esac
S="$(cd "$(dirname "$0")" && pwd)"
feed="${2:-/Users/jon/source/kerf-local-feed}"
checkout="$(git -C "${3:-$S}" rev-parse --show-toplevel)"
prefix="${PACK_PREFIX:-0.10.0}"
label="${PACK_LABEL:-offline}.$n"
rev="${PACK_REV:-HEAD}"
version="$prefix-$label"
packages=(Kerf.Kernel.Foundation Kerf.Kernel.ModelingData Kerf.Kernel.ModelingAlgorithms Kerf.Kernel.DataExchange Kerf.Modeling Kerf.Sketching)

mkdir -p "$feed"
feed="$(cd "$feed" && pwd)"
if ls "$feed" | grep -qi "\.$version\.s\?nupkg$"; then
  echo "$feed already holds packages of $version: take the next number" >&2
  exit 1
fi
# The renames into the feed are one file at a time, so a pack stopped among them would leave a version part there:
# every version in the feed must have all twelve files (six packages and their symbols), or nothing is packed
partial="$(ls "$feed" | sed -n "s/^Kerf\.[A-Za-z.]*\.\(${prefix//./\\.}-${label%.*}\.[0-9]*\)\.s\{0,1\}nupkg\$/\1/p" | sort | uniq -c | awk '$1 != 12 {print $2 " (" $1 " files)"}')"
if [ -n "$partial" ]; then
  echo "$feed holds part of a version, $partial: remove its files, then pack again" >&2
  exit 1
fi
if [ -n "$(git -C "$checkout" status --porcelain --untracked-files=no)" ]; then
  echo "$checkout has changes not committed: commit them, or pack a clean checkout (HEAD is what is packed)" >&2
  exit 1
fi

commit="$(git -C "$checkout" rev-parse "$rev^{commit}")"
work="$(mktemp -d "${TMPDIR:-/tmp}/kerf-offline-pack.XXXXXX")"
trap 'rm -rf "$work"' EXIT
# Its physical path: on macOS the temporary folder is under /var, a link to /private/var, and a project reached by both
# paths is two projects to MSBuild, so the kernel's references between its assemblies came apart
work="$(cd "$work" && pwd -P)"
mkdir "$work/src"
# Staged in a hidden folder of the feed's own, so the last step renames within one filesystem; a pack stopped part way
# leaves at most this folder, which NuGet doesn't read (it reads only the feed's top level), and the next pack of the
# same number clears it
staged="$feed/.staging-$n"
rm -rf "$staged"; mkdir "$staged"
trap 'rm -rf "$work" "$staged"' EXIT
git -C "$checkout" archive --format=tar "$commit" | tar -xf - -C "$work/src"
echo "Kerf $(git -C "$checkout" rev-parse --short "$commit") as $version into $feed"

# The properties pack-nuget.ps1 builds with, and the version from the command line
properties=(-c Release -nologo -nodeReuse:false "-p:VersionPrefix=$prefix" "-p:VersionSuffix=$label"
            -p:ContinuousIntegrationBuild=true "-p:RepositoryCommit=$commit")
for p in Kerf.Kernel.Foundation Kerf.Kernel.ModelingData Kerf.Kernel.ModelingAlgorithms Kerf.Kernel.DataExchange; do
  dotnet pack "$work/src/kernel/src/$p/$p.csproj" "${properties[@]}" -o "$staged"
done
dotnet pack "$work/src/modeling/src/Kerf.Modeling/Kerf.Modeling.csproj" "${properties[@]}" -o "$staged"
# Kerf.Sketching takes its label as KerfSketchingVersionSuffix, and must depend on the Kerf.Modeling packed with it
dotnet pack "$work/src/sketching/src/Kerf.Sketching/Kerf.Sketching.csproj" "${properties[@]}" \
  "-p:KerfSketchingVersionSuffix=$label" "-p:KerfSketchingDependsOn=$version" -o "$staged"

# Each package read back: its version, the version of every Kerf package it depends on, and its symbols
for p in "${packages[@]}"; do
  nupkg="$staged/$p.$version.nupkg"
  snupkg="$staged/$p.$version.snupkg"
  [ -f "$nupkg" ] || { echo "$p.$version.nupkg wasn't made" >&2; exit 1; }
  [ -f "$snupkg" ] || { echo "$p.$version.snupkg wasn't made" >&2; exit 1; }
  nuspec="$(unzip -p "$nupkg" "$p.nuspec")"
  got="$(printf '%s' "$nuspec" | sed -n 's:.*<version>\([^<]*\)</version>.*:\1:p' | head -1)"
  [ "$got" = "$version" ] || { echo "$p's package says it is $got, not $version" >&2; exit 1; }
  deps="$(printf '%s' "$nuspec" | grep -o '<dependency id="Kerf\.[^"]*" version="[^"]*"' | sed 's/<dependency id="\([^"]*\)" version="\([^"]*\)"/\1 \2/' || true)"
  wrong="$(printf '%s\n' "$deps" | awk -v v="$version" 'NF && $2 != v' || true)"
  [ -z "$wrong" ] || { echo "$p depends on $wrong, not $version" >&2; exit 1; }
  # Listed whole first: grep -q stops reading early, and under pipefail unzip's broken pipe would fail the check
  carried="$(unzip -l "$nupkg")"; symbols="$(unzip -l "$snupkg")"
  grep -q " lib/net10.0/$p.dll$" <<< "$carried" || { echo "$p's package has no lib/net10.0/$p.dll" >&2; exit 1; }
  grep -q " lib/net10.0/$p.pdb$" <<< "$symbols" || { echo "$p's symbol package has no lib/net10.0/$p.pdb" >&2; exit 1; }
  echo "$p $version: depends on $(if [ -n "$deps" ]; then printf '%s\n' "$deps" | paste -sd, - | sed 's/,/, /g'; else echo 'no Kerf package'; fi); symbols carried"
done

# Every package checked: into the feed by renames within its filesystem (mv within one filesystem is a rename)
for p in "${packages[@]}"; do
  mv "$staged/$p.$version.nupkg" "$staged/$p.$version.snupkg" "$feed/"
done
echo "Moved into $feed"
