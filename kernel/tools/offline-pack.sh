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
#   [checkout] the Kerf checkout whose HEAD is packed (default: the one holding this script); uncommitted changes in it
#              are not packed
# Packs the six packages Kerf.Modeling and Kerf.Sketching need, each depending on the others at the same version:
# Kerf.Kernel.Foundation, .ModelingData, .ModelingAlgorithms, .DataExchange, Kerf.Modeling and Kerf.Sketching. HEAD is
# copied (git archive) into a work folder and built there, in Release, so nothing is written into the checkout. Then
# each package's nuspec is read back: its version, and every Kerf package it depends on, must be this version.
set -euo pipefail
n="${1:?usage: offline-pack.sh <n> [feed] [checkout]}"
case "$n" in ''|*[!0-9]*) echo "<n> is a whole number (1, 2, 3…), not '$n'" >&2; exit 2 ;; esac
S="$(cd "$(dirname "$0")" && pwd)"
feed="${2:-/Users/jon/source/kerf-local-feed}"
checkout="$(git -C "${3:-$S}" rev-parse --show-toplevel)"
prefix=0.10.0
label="offline.$n"
version="$prefix-$label"

mkdir -p "$feed"
feed="$(cd "$feed" && pwd)"
if ls "$feed" | grep -qi "\.$version\.nupkg$"; then
  echo "$feed already holds packages of $version: take the next number" >&2
  exit 1
fi

commit="$(git -C "$checkout" rev-parse HEAD)"
if [ -n "$(git -C "$checkout" status --porcelain --untracked-files=no)" ]; then
  echo "Note: $checkout has uncommitted changes, which are not packed (HEAD is)"
fi
work="$(mktemp -d "${TMPDIR:-/tmp}/kerf-offline-pack.XXXXXX")"
trap 'rm -rf "$work"' EXIT
# Its physical path: on macOS the temporary folder is under /var, a link to /private/var, and a project reached by both
# paths is two projects to MSBuild, so the kernel's references between its assemblies came apart
work="$(cd "$work" && pwd -P)"
git -C "$checkout" archive --format=tar HEAD | tar -xf - -C "$work"
echo "Kerf $(git -C "$checkout" rev-parse --short HEAD) as $version into $feed"

# The properties pack-nuget.ps1 builds with, and the version from the command line
properties=(-c Release -nologo -nodeReuse:false "-p:VersionPrefix=$prefix" "-p:VersionSuffix=$label"
            -p:ContinuousIntegrationBuild=true "-p:RepositoryCommit=$commit")
for p in Kerf.Kernel.Foundation Kerf.Kernel.ModelingData Kerf.Kernel.ModelingAlgorithms Kerf.Kernel.DataExchange; do
  dotnet pack "$work/kernel/src/$p/$p.csproj" "${properties[@]}" -o "$feed"
done
dotnet pack "$work/modeling/src/Kerf.Modeling/Kerf.Modeling.csproj" "${properties[@]}" -o "$feed"
# Kerf.Sketching takes its label as KerfSketchingVersionSuffix, and must depend on the Kerf.Modeling packed with it
dotnet pack "$work/sketching/src/Kerf.Sketching/Kerf.Sketching.csproj" "${properties[@]}" \
  "-p:KerfSketchingVersionSuffix=$label" "-p:KerfSketchingDependsOn=$version" -o "$feed"

# Each package read back: its version, and the version of every Kerf package it depends on
for p in Kerf.Kernel.Foundation Kerf.Kernel.ModelingData Kerf.Kernel.ModelingAlgorithms Kerf.Kernel.DataExchange Kerf.Modeling Kerf.Sketching; do
  nupkg="$feed/$p.$version.nupkg"
  [ -f "$nupkg" ] || { echo "$nupkg wasn't made" >&2; exit 1; }
  nuspec="$(unzip -p "$nupkg" "$p.nuspec")"
  got="$(printf '%s' "$nuspec" | sed -n 's:.*<version>\([^<]*\)</version>.*:\1:p' | head -1)"
  [ "$got" = "$version" ] || { echo "$p's package says it is $got, not $version" >&2; exit 1; }
  deps="$(printf '%s' "$nuspec" | grep -o '<dependency id="Kerf\.[^"]*" version="[^"]*"' | sed 's/<dependency id="\([^"]*\)" version="\([^"]*\)"/\1 \2/' || true)"
  wrong="$(printf '%s\n' "$deps" | awk -v v="$version" 'NF && $2 != v' || true)"
  [ -z "$wrong" ] || { echo "$p depends on $wrong, not $version" >&2; exit 1; }
  echo "$p $version: depends on $(if [ -n "$deps" ]; then printf '%s\n' "$deps" | paste -sd, - | sed 's/,/, /g'; else echo 'no Kerf package'; fi)"
done
