#!/bin/bash
# run.sh [-o <folder>] [-v <version>] [-a <release> | -n] [-s] <package folder> [example ...]
# Runs the user guide's examples (examples/*.cs, or those named) on packed packages, each with `dotnet run`, and
# compares what each prints with the last release's (expected/<release>/). README.md has more.
#   <package folder>  the packed .nupkg files, as pack-nuget.ps1 or a release leaves them
#   -o <folder>       where to run them (default $KERF_WORK/guide-check-<version>, outside the repository)
#   -v <version>      the packages' version (default: the one Kerf.Modeling's or Kerf.Sketching's .nupkg names)
#   -a <release>      compare with expected/<release>/ (default: the latest there); -n compares with nothing
#   -s                save what each prints as expected/<version>/, for a release
# Exits 1 if an example fails or prints anything other than the release's output.
set -u
S="$(cd "$(dirname "$0")" && pwd)"
top="$(git -C "$S" rev-parse --show-toplevel)" || exit 1
main="$(dirname "$(git -C "$S" rev-parse --path-format=absolute --git-common-dir)")"
W="${KERF_WORK:-$(dirname "$main")/kerf-work}"
win() { if command -v cygpath > /dev/null; then cygpath -w "$1"; else printf '%s' "$1"; fi; }
usage() { sed -n '2,10p' "$0"; exit 2; }
out=; ver=; against=; compare=1; save=0
while getopts o:v:a:nsh opt; do
  case $opt in o) out=$OPTARG ;; v) ver=$OPTARG ;; a) against=$OPTARG ;; n) compare=0 ;; s) save=1 ;; *) usage ;; esac
done
shift $((OPTIND - 1))
[ $# -ge 1 ] || usage
feed="$(cd "$1" && pwd)" || exit 2; shift
if [ -z "$ver" ]; then
  ver="$(ls "$feed" | sed -nE 's/^Kerf\.(Modeling|Sketching)\.([0-9][0-9A-Za-z.+-]*)\.nupkg$/\2/p' | sort -u)"
  [ "$(printf '%s\n' "$ver" | grep -c .)" = 1 ] || { echo "Stopping: give -v; $feed holds Kerf.Modeling or Kerf.Sketching at: $ver"; exit 2; }
fi
[ $compare = 0 ] || [ -n "$against" ] || against="$(ls "$S/expected" 2> /dev/null | grep -vx next | sort -V | tail -1)"
[ $compare = 0 ] || [ -d "$S/expected/$against" ] || { echo "Stopping: no expected/$against"; exit 2; }
names=()
if [ $# = 0 ]; then set -- "$S"/examples/*.cs; fi
for f in "$@"; do
  b="$(basename "${f%.cs}")"
  [ -f "$S/examples/$b.cs" ] || { echo "Stopping: no example $b"; exit 2; }
  names+=("$b")
done
out="${out:-$W/guide-check-$ver}"
mkdir -p "$out" && out="$(cd "$out" && pwd)" || exit 1

# A folder of its own: the repository's SDK, Kerf's packages from the package folder alone, the rest from nuget.org,
# into a package cache of its own (Kerf's cleared first), so that neither the machine's cache nor an earlier pack of the
# same version is used
cp "$top/global.json" "$out/"
cat > "$out/nuget.config" <<EOF
<?xml version="1.0" encoding="utf-8"?>
<configuration>
  <packageSources>
    <clear />
    <add key="kerf" value="$(win "$feed")" />
    <add key="nuget.org" value="https://api.nuget.org/v3/index.json" />
  </packageSources>
  <packageSourceMapping>
    <packageSource key="kerf"><package pattern="Kerf.*" /></packageSource>
    <packageSource key="nuget.org"><package pattern="*" /></packageSource>
  </packageSourceMapping>
</configuration>
EOF
rm -rf "$out"/packages/kerf.*
export NUGET_PACKAGES="$(win "$out/packages")"
export DOTNET_PROCESSOR_COUNT=4 DOTNET_CLI_TELEMETRY_OPTOUT=1 MSBUILDNODECOUNT=1
cd "$out" || exit 1
echo "Kerf $ver from $feed, in $out$( [ $compare = 1 ] && echo ", against $against")"
for b in "${names[@]}"; do
  sed -E "s/^(#:package Kerf\.[A-Za-z.]+@)[0-9A-Za-z.+-]*/\1$ver/" "$S/examples/$b.cs" > "$b.cs"
  echo "=== $b.cs"; dotnet run --no-cache "$b.cs" > "$b.out" 2> "$b.err"; echo "exit $?" >> "$b.out"; cat "$b.out"; tail -5 "$b.err"
done

# what each printed, without line endings' differences or the folder a compiler warning names
norm() { sed -E 's/\r$//; s#^.*[\\/]([^\\/]+\.cs\()#\1#' "$1"; }
bad=0
echo "=== summary"
for b in "${names[@]}"; do
  if ! norm "$b.out" | tail -1 | grep -qx 'exit 0'; then echo "FAILED  $b ($(norm "$b.out" | tail -1))"; bad=1; fi
  if [ $save = 1 ]; then mkdir -p "$S/expected/$ver" && norm "$b.out" > "$S/expected/$ver/$b.out"; fi
  [ $compare = 1 ] || continue
  e="$S/expected/$against/$b.out"
  [ -f "$e" ] || [ ! -f "$S/expected/next/$b.out" ] || e="$S/expected/next/$b.out"   # added since that release
  if [ ! -f "$e" ]; then echo "new     $b (nothing in expected/$against)"
  elif diff <(norm "$e") <(norm "$b.out") > "$b.diff"; then echo "same    $b"; rm -f "$b.diff"
  else echo "DIFFERS $b, from $against:"; head -20 "$b.diff" | sed 's/^/    /'; bad=1; fi
done
[ $save = 0 ] || echo "saved as $S/expected/$ver/"
exit $bad
