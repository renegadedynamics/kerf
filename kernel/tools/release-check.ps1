<#
.SYNOPSIS
  The release check: users' cases on the last release's packages from nuget.org and on the candidate, warm, interleaved,
  median of 9. Exits non-zero, naming each case, on one more than 20% slower or giving a different result.
.DESCRIPTION
  Unit 13C (decision 2015). 0.4.0 shipped two slowdowns the rig couldn't see, because it had no part shaped like the
  user's: a small part fused onto a large one, 4 to 5 times 0.3.0's time, and a chamfer collapsing tight corners, 30 to
  80 times a plain one. The cases in benchmarks/Kerf.UserCases are users' parts, each with a fixed result; this script
  runs them on both sides and stops the release on any that is slower or different, until it's explained.

  Each side is the cases' program built against that side's Kerf: the last release's packages from nuget.org (-Last),
  and the candidate: its packages from a folder (-CandidatePackages, what tools/pack-nuget.ps1 wrote, which is what
  would ship), a version on nuget.org (-Candidate), or else this checkout's tree as it stands. Each package side restores
  into a package folder of its own, so no cached copy stands in, and the packages' SHA-512 hashes are printed. Both are
  published for win-x64, and each package side runs the assemblies NuGet gives that app from its packages, checked byte
  for byte.

  Each side's program is built from its own source (decision 48001): the last release's from the cases as they were at
  its tag (-LastSource, v<Last> by default), written for its API, and the candidate's from this checkout's tree
  (-CandidateSource; v<Candidate> by default with -Candidate). A release that renames the API the cases use can't
  compile the tree's cases against the last release's packages. The two sources have to define the same cases on the
  same inputs, and the check refuses, before timing anything, on any of these it isn't told about: a case in one source
  only (-Added, -Removed); a case whose description differs, a data file whose bytes differ (line endings aside), or a
  .cs file whose numbers differ, in order, comments aside (-InputsChanged, naming the case or the file). A rename
  changes no number, so the numbers are what a case's dimensions and settings are. The whole difference of the two
  sources is written to <Work>/cases-source.diff, and its size printed. Only cases in both sources, and those -Added,
  are run; a removed case is listed.

  JIT against JIT, by default (decision 2540). The packages have had three layouts: 0.3.0 to 0.6.0 a win-x64
  ReadyToRun build alone, in lib/net10.0; 0.7.0 the IL in lib and that build in runtimes/win-x64/lib/net10.0 (decision
  2466); from 0.8.0 the IL alone (decision 2537). So both programs run with DOTNET_ReadyToRun=0, and the JIT compiles
  every method on both sides, Kerf's and the framework's, whatever their packages carry: the same IL compiled the same
  way, so a change of time is the code's; every timed run follows the warm-ups, on both sides alike.
  -ReadyToRun compares what an application publishing ReadyToRun gets instead: both published with PublishReadyToRun and
  Kerf's crossgen settings (--opt-cross-module:* --Ot, kernel/Directory.Build.props); a side whose packages carry a
  win-x64 build runs it as shipped, and an IL-only side, or the tree, is compiled by that publish with the settings
  those builds were compiled with. The two then differ only in which crossgen2 compiled them.

  Both programs stay running for the whole check, so every run is warm. Each case is run -WarmUp times on each side, then
  -Runs times, the two sides alternating case by case and taking turns to go first, so a machine's load falls on both
  alike; a case's figure is the median of its runs (the lower middle). Its operands are read untimed on its first run.

  A case stops the release when, on the candidate:
  - its median time is more than -SlowerPercent over the last release's;
  - its result (each shape's volume to -VolumeTolerance relative, validity and face count; or its failure) differs from
    the last release's, or from the case's fixed result in the cases' Expected.cs, or from one run to the next.
  A case the last release can't run (it uses a later API) has no baseline: it's checked against its fixed result only,
  and named. -Explained lists cases whose stop has been explained (a decision says why): they're shown, and don't stop it.

  Kerf.Sketching isn't checked here (decision 2497): it has no release on nuget.org to compare with yet, and the users'
  cases are parts, which don't use it. Its packages in -CandidatePackages' folder are ignored; pack-nuget.ps1's smoke
  test solves sketches on them.

  Exit codes: 0, nothing stops the release; 1, a case stops it, or the check couldn't run.
.PARAMETER Last
  The last release's version on nuget.org. By default the newest version there that isn't a prerelease.
.PARAMETER LastPackages
  The last release's packages from a folder (what tools/pack-nuget.ps1 wrote for it, nuget-release\<version>) in place
  of nuget.org, for a machine without the network; -Last is then required, and the folder must hold its Kerf.Modeling.
  Kerf's packages come from the folders alone (package source mapping), so with both sides from folders nuget.org is
  never asked, and NuGet's audit is off for both builds.
.PARAMETER Candidate
  The candidate as a version on nuget.org (to check a published release against an earlier one).
.PARAMETER CandidatePackages
  The candidate as packages in a folder: tools/pack-nuget.ps1's output. Without this or -Candidate, this checkout's tree.
.PARAMETER LastSource
  The git ref whose cases the last release's side is built from, or 'tree' for this checkout's. v<Last> by default; a
  ref that doesn't exist, or doesn't hold the cases (before 0.5.0's tag), stops the check.
.PARAMETER CandidateSource
  The same for the candidate's side: this checkout's tree by default, or v<Candidate> with -Candidate.
.PARAMETER Added
  Cases in the candidate's source only, each as <case>=<why>; several separated by ';'. They run with no baseline.
.PARAMETER Removed
  Cases in the last release's source only, each as <case>=<why>; several separated by ';'. They aren't run.
.PARAMETER InputsChanged
  Cases or files whose inputs differ between the two sources, each as <case or file>=<why> (a file as its path in the
  cases' folder, with '/'); several separated by ';'. They are run and compared as usual, and listed.
.PARAMETER Runs
  Timed runs of each case on each side.
.PARAMETER WarmUp
  Untimed runs of each case on each side first.
.PARAMETER SlowerPercent
  How much slower than the last release, in percent of its median, stops the release.
.PARAMETER VolumeTolerance
  How far a volume may move, relative, and still be the same result. The cases' own test uses 1e-6 too.
.PARAMETER Explained
  Cases whose stop is explained: reported, but not a reason to exit non-zero.
.PARAMETER ReadyToRun
  Compare both sides published ReadyToRun, as an application publishing ReadyToRun runs them, rather than JIT against
  JIT (the default).
.PARAMETER Only
  Run only these cases.
.PARAMETER Work
  A folder for the copies, the packages and the builds, which is kept; a new temporary one, removed afterwards, if not given.
.PARAMETER Out
  Also write the report to this file.
.PARAMETER RunTimeoutSeconds
  How long one run of a case may take before the check stops it as a hang.
.EXAMPLE
  kernel/tools/release-check.ps1 -CandidatePackages ../nuget-release/0.7.0
.EXAMPLE
  kernel/tools/release-check.ps1 -Last 0.3.0 -Candidate 0.4.0
.EXAMPLE
  kernel/tools/release-check.ps1 -Last 0.9.0 -LastPackages ../nuget-release/0.9.0 -CandidatePackages ../nuget-release/0.10.0
.EXAMPLE
  kernel/tools/release-check.ps1 -Last 0.10.0 -LastPackages ../nuget-release/0.10.0 -CandidatePackages ../nuget-release/0.11.0 -Added 'new-case=a user''s part, new in 0.11.0'
#>
param(
  [string] $Last = '',
  [string] $LastPackages = '',
  [string] $Candidate = '',
  [string] $CandidatePackages = '',
  [string] $LastSource = '',
  [string] $CandidateSource = '',
  [string[]] $Added = @(),
  [string[]] $Removed = @(),
  [string[]] $InputsChanged = @(),
  [int] $Runs = 9,
  [int] $WarmUp = 2,
  [double] $SlowerPercent = 20,
  [double] $VolumeTolerance = 1e-6,
  [string[]] $Explained = @(),
  [string[]] $Only = @(),
  [switch] $ReadyToRun,
  [string] $Work = '',
  [string] $Out = '',
  [int] $RunTimeoutSeconds = 600
)
$ErrorActionPreference = 'Stop'
# powershell -File passes -Only a,b as one string
$Explained = @($Explained | ForEach-Object { $_ -split ',' } | Where-Object { $_ })
$Only = @($Only | ForEach-Object { $_ -split ',' } | Where-Object { $_ })
# <subject>=<why>, several separated by ';' (a reason may hold commas)
function Read-Reasons([string[]] $items, [string] $what) {
  $map = [ordered] @{}
  foreach ($item in @($items | ForEach-Object { $_ -split ';' } | ForEach-Object { $_.Trim() } | Where-Object { $_ })) {
    $subject, $reason = $item.Split('=', 2)
    if (-not $reason -or -not $reason.Trim()) { throw "-$what '$item' gives no reason: write <name>=<why>" }
    $map[$subject.Trim()] = $reason.Trim()
  }
  $map
}
# (new names: the parameters keep their [string[]] type)
$addedCases = Read-Reasons $Added 'Added'
$removedCases = Read-Reasons $Removed 'Removed'
$changedInputs = Read-Reasons $InputsChanged 'InputsChanged'
$invariant = [Globalization.CultureInfo]::InvariantCulture
$nugetOrg = 'https://api.nuget.org/v3/index.json'
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12

$report = New-Object Collections.ArrayList
function Say([string] $line = '') {
  [void] $report.Add($line)
  Write-Host $line
}

# Total CPU over an interval, as tools/bench.ps1 reads it: the check runs on a loaded machine too, and says how loaded
Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class KerfReleaseCheckCpu {
  [DllImport("kernel32.dll", SetLastError = true)]
  private static extern bool GetSystemTimes(out long idle, out long kernel, out long user);
  public static double Percent(int milliseconds) {
    long i0, k0, u0, i1, k1, u1;
    GetSystemTimes(out i0, out k0, out u0);
    System.Threading.Thread.Sleep(milliseconds);
    GetSystemTimes(out i1, out k1, out u1);
    long total = (k1 - k0) + (u1 - u0); // kernel time includes idle
    return total > 0 ? 100.0 * (total - (i1 - i0)) / total : 0;
  }
}
'@

# Whether an assembly holds ReadyToRun code: as tools/pack-nuget.ps1
function Test-ReadyToRun([string] $assembly) {
  $b = [IO.File]::ReadAllBytes($assembly)
  $pe = [BitConverter]::ToInt32($b, 0x3C)
  $sections = [BitConverter]::ToUInt16($b, $pe + 6)
  $optional = $pe + 24
  $optionalSize = [BitConverter]::ToUInt16($b, $pe + 20)
  $directories = $optional + $(if ([BitConverter]::ToUInt16($b, $optional) -eq 0x20B) { 112 } else { 96 })
  $cliRva = [BitConverter]::ToInt32($b, $directories + 14 * 8)
  for ($i = 0; $i -lt $sections; $i++) {
    $section = $optional + $optionalSize + 40 * $i
    $va = [BitConverter]::ToInt32($b, $section + 12)
    $size = [BitConverter]::ToInt32($b, $section + 8)
    if ($cliRva -ge $va -and $cliRva -lt $va + $size) {
      $cli = $cliRva - $va + [BitConverter]::ToInt32($b, $section + 20)
      return [BitConverter]::ToInt32($b, $cli + 68) -gt 0
    }
  }
  $false
}

if ($Candidate -and $CandidatePackages) { throw 'Give -Candidate or -CandidatePackages, not both' }
if ($LastPackages) {
  if (-not $Last) { throw 'Give -Last with -LastPackages' }
  $LastPackages = (Resolve-Path $LastPackages).Path
  if (-not (Test-Path (Join-Path $LastPackages "Kerf.Modeling.$Last.nupkg"))) { throw "no Kerf.Modeling.$Last.nupkg in $LastPackages" }
}
elseif (-not $Last) {
  $listed = Invoke-RestMethod 'https://api.nuget.org/v3-flatcontainer/kerf.modeling/index.json'
  $Last = @($listed.versions | Where-Object { $_ -notmatch '-' } | Sort-Object { [Version] $_ })[-1]
  if (-not $Last) { throw "nuget.org lists no release of Kerf.Modeling" }
}
$kernel = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$repo = (Resolve-Path (Join-Path $kernel '..')).Path
$cases = Join-Path $kernel 'benchmarks/Kerf.UserCases'
$keepWork = [bool] $Work
if (-not $Work) { $Work = Join-Path ([IO.Path]::GetTempPath()) ('kerf-release-check-' + [guid]::NewGuid().ToString('N')) }
New-Item -ItemType Directory -Force $Work | Out-Null
$Work = (Resolve-Path $Work).Path
# Nothing above the copies is imported into their builds
'<Project />' | Set-Content -Encoding utf8 (Join-Path $Work 'Directory.Build.props')
'<Project />' | Set-Content -Encoding utf8 (Join-Path $Work 'Directory.Build.targets')

$candidateText = if ($CandidatePackages) {
  $CandidatePackages = (Resolve-Path $CandidatePackages).Path
  $package = Get-ChildItem $CandidatePackages -Filter 'Kerf.Modeling.*.nupkg' | Where-Object { $_.Name -notmatch '\.symbols\.nupkg$' } | Select-Object -First 1
  if (-not $package) { throw "no Kerf.Modeling package in $CandidatePackages" }
  $candidateVersion = $package.Name.Substring('Kerf.Modeling.'.Length) -replace '\.nupkg$', ''
  "Kerf.Modeling $candidateVersion from $CandidatePackages"
}
elseif ($Candidate) { $candidateVersion = $Candidate; "Kerf.Modeling $Candidate from nuget.org" }
else {
  $commit = (git -C $repo rev-parse --short HEAD).Trim()
  $dirty = if (git -C $repo status --porcelain) { ' with uncommitted changes' } else { '' }
  "this checkout's tree, $commit$dirty"
}

# A package folder's paths can be longer than Windows PowerShell's Remove-Item manages
function Remove-Folder([string] $folder) {
  cmd /c rd /s /q "\\?\$folder"
  if (Test-Path $folder) { throw "couldn't remove $folder" }
}

# Every file of the cases' program but the builds' own, the v0.16 enclosure's project's included (unit 14D)
function Copy-Cases([string] $from, [string] $to) {
  foreach ($file in Get-ChildItem $from -Recurse -File) {
    $relative = $file.FullName.Substring($from.Length).TrimStart('\', '/')
    if ($relative -match '(^|[\\/])(bin|obj)[\\/]') { continue }
    $target = Join-Path $to $relative
    New-Item -ItemType Directory -Force (Split-Path $target) | Out-Null
    Copy-Item $file.FullName $target
  }
}

# A side's cases, copied to <Work>/source-<side>: a git ref's, as written for that release's API (decision 48001), or
# this checkout's tree as it stands
function Get-CaseSource([string] $name, [string] $ref, [string] $parameter) {
  $dir = Join-Path $Work "source-$name"
  if (Test-Path $dir) { Remove-Folder $dir }
  New-Item -ItemType Directory -Force $dir | Out-Null
  if ($ref -eq 'tree') {
    Copy-Cases $cases $dir
    return @{ Dir = $dir; Text = "this checkout's tree" }
  }
  $commit = git -C $repo rev-parse --verify --quiet "$ref^{commit}"
  if ($LASTEXITCODE -or -not $commit) {
    throw "no git ref $ref for the $name side's cases: give -$parameter <ref>, or -$parameter tree for this checkout's"
  }
  $commit = "$commit".Trim()
  $relative = 'kernel/benchmarks/Kerf.UserCases'
  if (-not (git -C $repo ls-tree --name-only $commit -- "$relative/Kerf.UserCases.csproj")) {
    throw "$ref ($($commit.Substring(0, 9))) has no $relative, for the $name side: give -$parameter <ref>, or -$parameter tree"
  }
  $archive = Join-Path $Work "source-$name.tar"
  git -C $repo archive --format=tar -o $archive $commit -- $relative
  if ($LASTEXITCODE) { throw "git archive of $relative at $ref failed" }
  $extracted = Join-Path $Work "source-$name-archive"
  if (Test-Path $extracted) { Remove-Folder $extracted }
  New-Item -ItemType Directory -Force $extracted | Out-Null
  tar -xf $archive -C $extracted
  if ($LASTEXITCODE) { throw "unpacking $archive failed" }
  Copy-Cases (Join-Path $extracted $relative) $dir
  Remove-Folder $extracted
  Remove-Item $archive
  @{ Dir = $dir; Text = "$ref ($($commit.Substring(0, 9)))" }
}

# A .cs file's numbers in order, its comments aside: a rename changes none of them, so they are what its cases'
# dimensions and settings are
function Get-Numbers([string] $file) {
  $text = [IO.File]::ReadAllText($file)
  $text = [regex]::Replace($text, '/\*.*?\*/', ' ', 'Singleline')
  $text = [regex]::Replace($text, '//[^\n]*', ' ')
  , @([regex]::Matches($text, '\b\d+(?:\.\d+)?(?:[eE][-+]?\d+)?\b') | ForEach-Object { $_.Value })
}

# How the two sources' inputs differ: a data file's bytes (line endings aside, which git's checkout sets), a .cs file's
# numbers, or a file in one only. Expected.cs is left out: it holds results, which the check compares as measured
function Compare-CaseSources([string] $lastDir, [string] $candidateDir) {
  $files = @{}
  foreach ($root in $lastDir, $candidateDir) {
    foreach ($f in Get-ChildItem $root -Recurse -File) { $files[$f.FullName.Substring($root.Length).TrimStart('\', '/').Replace('\', '/')] = $true }
  }
  foreach ($relative in @($files.Keys | Sort-Object)) {
    $isData = $relative -like 'data/*'
    if (-not $isData -and ($relative -notlike '*.cs' -or $relative -eq 'Expected.cs')) { continue }
    $x = Join-Path $lastDir $relative
    $y = Join-Path $candidateDir $relative
    if (-not (Test-Path $x)) { @{ Subject = $relative; What = "in the candidate's source only" } }
    elseif (-not (Test-Path $y)) { @{ Subject = $relative; What = "in $Last's source only" } }
    elseif ($isData) {
      $a = [IO.File]::ReadAllText($x).Replace("`r`n", "`n")
      $b = [IO.File]::ReadAllText($y).Replace("`r`n", "`n")
      if ($a -cne $b) { @{ Subject = $relative; What = 'its bytes differ' } }
    }
    else {
      $a = Get-Numbers $x
      $b = Get-Numbers $y
      $i = 0
      while ($i -lt $a.Count -and $i -lt $b.Count -and $a[$i] -ceq $b[$i]) { $i++ }
      if ($i -lt $a.Count -or $i -lt $b.Count) {
        $was = if ($i -lt $a.Count) { $a[$i] } else { 'nothing' }
        $is = if ($i -lt $b.Count) { $b[$i] } else { 'nothing' }
        @{ Subject = $relative; What = "its numbers differ ($($a.Count) and $($b.Count)), first at number $($i + 1): $was became $is" }
      }
    }
  }
}

# A program's cases, name to description, in its order
function Get-CaseList($side) {
  $list = [ordered] @{}
  foreach ($line in @(& $side.Exe list)) {
    $name, $description = "$line".Split("`t", 2)
    $list[$name] = $description
  }
  if ($LASTEXITCODE -or -not $list.Count) { throw "$($side.Name)'s program listed no cases" }
  $list
}

# A side: the cases' program from its source, restored and published against that side's Kerf
function New-Side([string] $name, [string] $version, [string] $localPackages, [string] $source) {
  $dir = Join-Path $Work $name
  if (Test-Path $dir) { Remove-Folder $dir }
  New-Item -ItemType Directory -Force $dir | Out-Null
  Copy-Cases $source $dir
  $packages = Join-Path $dir 'packages'
  $local = if ($localPackages) { "    <add key=`"candidate`" value=`"$localPackages`" />`n" } else { '' }
  # Kerf's packages from one source only: a local folder may hold a version nuget.org has too
  $mapping = if ($localPackages) {
    "  <packageSourceMapping>`n    <packageSource key=`"candidate`"><package pattern=`"Kerf.*`" /></packageSource>`n    <packageSource key=`"nuget.org`"><package pattern=`"*`" /></packageSource>`n  </packageSourceMapping>`n"
  } else { '' }
  $config = if ($version) { "  <config><add key=`"globalPackagesFolder`" value=`"$packages`" /></config>`n" } else { '' }
  "<?xml version=`"1.0`" encoding=`"utf-8`"?>`n<configuration>`n$config  <packageSources>`n    <clear />`n$local    <add key=`"nuget.org`" value=`"$nugetOrg`" />`n  </packageSources>`n$mapping</configuration>`n" |
    Set-Content -Encoding utf8 (Join-Path $dir 'nuget.config')
  $properties = @(if ($version) { "-p:KerfPackageVersion=$version" } else { "-p:KerfModelingRoot=$repo/modeling/" })
  # NuGet's audit asks nuget.org, which a side from folders alone (-LastPackages) mustn't need
  if ($LastPackages) { $properties += '-p:NuGetAudit=false' }
  # Published ReadyToRun, with the crossgen settings Kerf's own win-x64 builds were compiled with (decision 1689), for
  # whatever on the side isn't compiled already
  if ($ReadyToRun) { $properties += '-p:PublishReadyToRun=true', '-p:PublishReadyToRunCrossgen2ExtraArgs=--opt-cross-module:*%3B--Ot' }
  $bin = Join-Path $dir 'bin-published'
  $log = Join-Path $dir 'publish.log'
  dotnet publish (Join-Path $dir 'Kerf.UserCases.csproj') -c Release -nologo -v q -r win-x64 --self-contained false `
    @properties -o $bin *> $log
  if ($LASTEXITCODE) { Get-Content $log | Select-Object -Last 30; throw "building the cases for $name failed: $log" }
  $builds = @()
  foreach ($a in 'Kerf.Kernel.Foundation', 'Kerf.Kernel.ModelingData', 'Kerf.Kernel.ModelingAlgorithms', 'Kerf.Kernel.DataExchange', 'Kerf.Modeling') {
    $published = Join-Path $bin "$a.dll"
    if ($ReadyToRun -and -not (Test-ReadyToRun $published)) { throw "$a for $name isn't ReadyToRun" }
    $from = 'compiled from the tree'
    if ($version) {
      # What NuGet gives a win-x64 app from the package: its runtimes/win-x64 build if it has one, else lib's
      $folder = Join-Path $packages "$($a.ToLowerInvariant())/$($version.ToLowerInvariant())"
      $shipped = @("runtimes/win-x64/lib/net10.0/$a.dll", "lib/net10.0/$a.dll") | ForEach-Object { Join-Path $folder $_ } | Where-Object { Test-Path $_ } | Select-Object -First 1
      if (-not $shipped) { throw "$a for ${name}: its package has no assembly for win-x64" }
      $isShipped = (Get-FileHash $published).Hash -eq (Get-FileHash $shipped).Hash
      $from = $shipped.Substring($folder.Length + 1).Replace('\', '/')
      if (Test-ReadyToRun $shipped) {
        # A package's own ReadyToRun build is used as it is, either way
        if (-not $isShipped) { throw "$a for $name isn't the win-x64 build in its package" }
        $from += ', ReadyToRun as shipped'
      }
      elseif ($ReadyToRun) {
        if ($isShipped) { throw "$a for $name wasn't compiled by the publish" }
        $from += ', its IL compiled by the publish'
      }
      elseif (-not $isShipped) { throw "$a for $name isn't the assembly in its package" }
      else { $from += ', IL' }
    }
    $builds += "${a}: $from"
  }
  $hashes = @()
  if ($version) {
    foreach ($sha in Get-ChildItem (Join-Path $packages 'kerf.*') -Recurse -Filter '*.nupkg.sha512') {
      $hashes += "$($sha.Directory.Parent.Name) $($sha.Directory.Name): SHA-512 $((Get-Content $sha.FullName -Raw).Trim())"
    }
  }
  @{ Name = $name; Exe = (Join-Path $bin 'Kerf.UserCases.exe'); Hashes = $hashes; Builds = $builds }
}

# A running copy of a side's program, which answers "run <case>" with a line
function Start-Runner($side) {
  $info = New-Object Diagnostics.ProcessStartInfo
  $info.FileName = $side.Exe
  $info.Arguments = 'serve'
  $info.UseShellExecute = $false
  $info.RedirectStandardInput = $true
  $info.RedirectStandardOutput = $true
  $info.StandardOutputEncoding = New-Object Text.UTF8Encoding($false)
  $info.WorkingDirectory = Split-Path $side.Exe
  # JIT against JIT: no precompiled code used on either side, Kerf's or the framework's
  if (-not $ReadyToRun) { $info.EnvironmentVariables['DOTNET_ReadyToRun'] = '0' }
  $process = [Diagnostics.Process]::Start($info)
  $side.Process = $process
  $ready = Read-Answer $side 120
  $p = $ready.Split("`t")
  if ($p[0] -ne 'ready') { throw "$($side.Name) didn't start: $ready" }
  $side.Version = $p[1]
  $side.Runtime = $p[2]
}

function Read-Answer($side, [int] $seconds) {
  $pending = $side.Process.StandardOutput.ReadLineAsync()
  if (-not $pending.Wait([TimeSpan]::FromSeconds($seconds))) {
    # The check started this process and holds it: stopping it can't touch anything else
    $side.Process.Kill()
    throw "$($side.Name) gave no answer in $seconds s: a hang, or a case far slower than it should be"
  }
  if ($null -eq $pending.Result) { throw "$($side.Name) stopped: exit code $($side.Process.ExitCode)" }
  $pending.Result
}

function Invoke-Case($side, [string] $case) {
  $side.Process.StandardInput.WriteLine("run $case")
  $side.Process.StandardInput.Flush()
  $p = (Read-Answer $side $RunTimeoutSeconds).Split("`t")
  if ($p[0] -ne $case) { throw "$($side.Name) answered for '$($p[0])', not $case" }
  [pscustomobject]@{ Ms = [double]::Parse($p[1], $invariant); Bytes = [double]::Parse($p[2], $invariant); IsFixed = $p[3] -eq 'yes'; Result = $p[4] }
}

# A result line as shapes: absent, failed: why, or label=volume,valid,faces;...
function Read-Result([string] $text) {
  if ($text -eq 'absent') { return @{ Kind = 'absent' } }
  if ($text.StartsWith('failed')) { return @{ Kind = 'failed'; Text = $text } }
  $shapes = @(foreach ($item in $text.Split(';')) {
      $label, $rest = $item.Split('=', 2)
      $v = $rest.Split(',')
      @{ Label = $label; Volume = [double]::Parse($v[0], $invariant); Valid = $v[1]; Faces = $v[2] }
    })
  @{ Kind = 'shapes'; Shapes = $shapes }
}

# Whether two results are the same: as the cases' CaseResult.Matches
function Test-SameResult([string] $a, [string] $b) {
  $x = Read-Result $a
  $y = Read-Result $b
  if ($x.Kind -ne $y.Kind) { return $false }
  if ($x.Kind -ne 'shapes') { return $true }
  if ($x.Shapes.Count -ne $y.Shapes.Count) { return $false }
  for ($i = 0; $i -lt $x.Shapes.Count; $i++) {
    $s = $x.Shapes[$i]
    $t = $y.Shapes[$i]
    if ($s.Label -ne $t.Label -or $s.Valid -ne $t.Valid -or $s.Faces -ne $t.Faces) { return $false }
    if ([Math]::Abs($s.Volume - $t.Volume) -gt $VolumeTolerance * [Math]::Max([Math]::Abs($s.Volume), [Math]::Abs($t.Volume))) { return $false }
  }
  $true
}

# A result in a few words: its total volume, faces and any invalid shape, or its failure
function Format-Result([string] $text) {
  $r = Read-Result $text
  switch ($r.Kind) {
    'absent' { 'not in this version' }
    'failed' { $text }
    default {
      $volume = ($r.Shapes | ForEach-Object { $_.Volume } | Measure-Object -Sum).Sum
      $faces = ($r.Shapes | ForEach-Object { [int] $_.Faces } | Measure-Object -Sum).Sum
      $invalid = @($r.Shapes | Where-Object { $_.Valid -ne 'valid' }).Count
      $shapes = if ($r.Shapes.Count -gt 1) { "$($r.Shapes.Count) shapes, " } else { '' }
      "$shapes" + 'volume ' + $volume.ToString('F3', $invariant) + ", $faces faces" + $(if ($invalid) { ", $invalid INVALID" } else { '' })
    }
  }
}

function Get-Median([double[]] $values) {
  $sorted = @($values | Sort-Object)
  $sorted[[int][Math]::Floor(($sorted.Count - 1) / 2)]
}

$sides = @()
try {
  $startLoad = [KerfReleaseCheckCpu]::Percent(5000)
  Say "Release check: users' cases, warm, interleaved, median of $Runs"
  Say $(if ($ReadyToRun) { 'Compiled: both published ReadyToRun for win-x64, as an application publishing ReadyToRun runs them (-ReadyToRun)' }
    else { 'Compiled: JIT against JIT, DOTNET_ReadyToRun=0 on both sides, whatever their packages carry' })
  Say "Last release: Kerf.Modeling $Last from $(if ($LastPackages) { $LastPackages } else { 'nuget.org' })"
  Say "Candidate:    $candidateText"
  $lastFrom = Get-CaseSource 'last' $(if ($LastSource) { $LastSource } else { "v$Last" }) 'LastSource'
  $candidateFrom = Get-CaseSource 'candidate' $(if ($CandidateSource) { $CandidateSource } elseif ($Candidate) { "v$Candidate" } else { 'tree' }) 'CandidateSource'
  Say "Cases:        the last release's from $($lastFrom.Text), the candidate's from $($candidateFrom.Text) (decision 48001)"
  # The whole difference, for a reader; what the check holds to is below
  $diff = Join-Path $Work 'cases-source.diff'
  cmd /c "git diff --no-index --no-color --ignore-cr-at-eol `"$($lastFrom.Dir)`" `"$($candidateFrom.Dir)`" > `"$diff`" 2>&1"
  $stat = @(cmd /c "git diff --no-index --numstat --ignore-cr-at-eol `"$($lastFrom.Dir)`" `"$($candidateFrom.Dir)`" 2>nul")
  $plus = [int] ($stat | ForEach-Object { [int] ("$_".Split("`t")[0] -replace '\D', '0') } | Measure-Object -Sum).Sum
  $minus = [int] ($stat | ForEach-Object { [int] ("$_".Split("`t")[1] -replace '\D', '0') } | Measure-Object -Sum).Sum
  Say "  the two sources: $($stat.Count) files differ, +$plus -$minus lines, in $diff"
  Say "Building both sides in $Work"
  $lastSide = New-Side 'last' $Last $LastPackages $lastFrom.Dir
  $candidateSide = if ($CandidatePackages) { New-Side 'candidate' $candidateVersion $CandidatePackages $candidateFrom.Dir }
  elseif ($Candidate) { New-Side 'candidate' $Candidate '' $candidateFrom.Dir }
  else { New-Side 'candidate' '' '' $candidateFrom.Dir }
  $sides = @($lastSide, $candidateSide)
  foreach ($h in $lastSide.Hashes + $candidateSide.Hashes) { Say "  $h" }
  foreach ($side in $sides) { foreach ($b in $side.Builds) { Say "  $($side.Name) $b" } }

  # The same cases on the same inputs on both sides, or each difference named with its reason (decision 48001)
  $lastCases = Get-CaseList $lastSide
  $candidateCases = Get-CaseList $candidateSide
  $refusals = New-Object Collections.ArrayList
  $listed = New-Object Collections.ArrayList
  $differs = @{}
  foreach ($n in $candidateCases.Keys) {
    if ($lastCases.Contains($n)) { continue }
    $differs["added $n"] = $true
    if ($addedCases.Contains($n)) { [void] $listed.Add("$n is new, in the candidate's source only (-Added): $($addedCases[$n])") }
    else { [void] $refusals.Add("$n is in the candidate's source only: give -Added '$n=<why>'") }
  }
  foreach ($n in $lastCases.Keys) {
    if ($candidateCases.Contains($n)) {
      if ($lastCases[$n] -cne $candidateCases[$n]) {
        $differs["inputs $n"] = $true
        $what = "${n}'s description differs: '$($lastCases[$n])' became '$($candidateCases[$n])'"
        if ($changedInputs.Contains($n)) { [void] $listed.Add("$what (-InputsChanged): $($changedInputs[$n])") }
        else { [void] $refusals.Add("${what}: give -InputsChanged '$n=<why>'") }
      }
      continue
    }
    $differs["removed $n"] = $true
    if ($removedCases.Contains($n)) { [void] $listed.Add("$n was removed, in $Last's source only, not run (-Removed): $($removedCases[$n])") }
    else { [void] $refusals.Add("$n is in $Last's source only: give -Removed '$n=<why>'") }
  }
  foreach ($d in @(Compare-CaseSources $lastFrom.Dir $candidateFrom.Dir)) {
    $differs["inputs $($d.Subject)"] = $true
    if ($changedInputs.Contains($d.Subject)) { [void] $listed.Add("$($d.Subject): $($d.What) (-InputsChanged): $($changedInputs[$d.Subject])") }
    else { [void] $refusals.Add("$($d.Subject): $($d.What): give -InputsChanged '$($d.Subject)=<why>'") }
  }
  # A reason given for a difference that isn't there is out of date, or names the wrong thing
  foreach ($k in $addedCases.Keys) { if (-not $differs["added $k"]) { [void] $refusals.Add("-Added names $k, which isn't in the candidate's source only") } }
  foreach ($k in $removedCases.Keys) { if (-not $differs["removed $k"]) { [void] $refusals.Add("-Removed names $k, which isn't in $Last's source only") } }
  foreach ($k in $changedInputs.Keys) { if (-not $differs["inputs $k"]) { [void] $refusals.Add("-InputsChanged names $k, whose inputs don't differ") } }
  Say ("  the two sources: $($candidateCases.Count) cases in the candidate's, $($lastCases.Count) in $Last's; " +
    $(if ($differs.Count) { "$($differs.Count) differences" } else { 'the same cases, descriptions, data and numbers' }))
  foreach ($l in $listed) { Say "  listed: $l" }
  if ($refusals.Count) {
    Say
    Say "REFUSED, nothing was run: the two sources' cases differ where no reason was given, or a reason names no difference ($($refusals.Count)), so their results wouldn't be known to compare:"
    foreach ($r in $refusals) { Say "  $r" }
    if ($Out) { [IO.File]::WriteAllLines($Out, [string[]] $report.ToArray(), (New-Object Text.UTF8Encoding($false))) }
    throw "refused: $($refusals.Count) differences between the two sources' cases without a reason, or reasons without a difference"
  }

  foreach ($side in $sides) { Start-Runner $side }
  Say "Loaded: last $($lastSide.Version), candidate $($candidateSide.Version), .NET $($candidateSide.Runtime)"
  Say ("Total CPU before starting: " + $startLoad.ToString('F1', $invariant) + "%, which falls on both sides alike")

  # Every case in the candidate's source: those in both, and those -Added, which the last release's program answers absent
  $names = @($candidateCases.Keys)
  if ($Only) {
    foreach ($o in $Only) { if ($names -notcontains $o) { throw "no case is called $o in the candidate's source" } }
    $names = @($names | Where-Object { $Only -contains $_ })
  }
  $runsOf = @{}
  foreach ($n in $names) { $runsOf[$n] = @{ last = (New-Object Collections.ArrayList); candidate = (New-Object Collections.ArrayList) } }
  $clock = [Diagnostics.Stopwatch]::StartNew()
  for ($round = 0; $round -lt $WarmUp + $Runs; $round++) {
    foreach ($n in $names) {
      # Taking turns to go first, so neither side always runs just after the other
      $order = if (($round + [Array]::IndexOf($names, $n)) % 2 -eq 0) { $sides } else { @($sides[1], $sides[0]) }
      foreach ($side in $order) {
        $run = Invoke-Case $side $n
        if ($round -ge $WarmUp) { [void] $runsOf[$n][$side.Name].Add($run) }
      }
    }
    $what = if ($round -lt $WarmUp) { "warm-up $($round + 1) of $WarmUp" } else { "run $($round - $WarmUp + 1) of $Runs" }
    Write-Host "  $what done, $([int] $clock.Elapsed.TotalSeconds) s"
  }
  $endLoad = [KerfReleaseCheckCpu]::Percent(2000)

  Say
  Say ('{0,-20} {1,10} {2,10} {3,8} {4,10} {5,10}  {6}' -f 'case', 'last ms', 'cand. ms', 'change', 'last MB', 'cand. MB', 'verdict')
  $stops = New-Object Collections.ArrayList
  $notes = New-Object Collections.ArrayList
  foreach ($n in $names) {
    $l = $runsOf[$n].last
    $c = $runsOf[$n].candidate
    $reasons = New-Object Collections.ArrayList
    $lastResult = $l[0].Result
    $candidateResult = $c[0].Result
    $lastAbsent = $lastResult -eq 'absent'
    if ($candidateResult -eq 'absent') { [void] $reasons.Add('the candidate can''t run it') }
    if (@($c | Where-Object { -not (Test-SameResult $_.Result $candidateResult) }).Count) { [void] $reasons.Add('its result changed from one run to the next') }
    if (@($c | Where-Object { -not $_.IsFixed }).Count) { [void] $reasons.Add("not its fixed result: $(Format-Result $candidateResult)") }
    $lastMs = Get-Median @($l | ForEach-Object { $_.Ms })
    $candidateMs = Get-Median @($c | ForEach-Object { $_.Ms })
    $lastMB = (Get-Median @($l | ForEach-Object { $_.Bytes })) / 1e6
    $candidateMB = (Get-Median @($c | ForEach-Object { $_.Bytes })) / 1e6
    $change = ''
    if ($lastAbsent) { [void] $notes.Add("$n has no baseline: $Last can't run it, so it's checked against its fixed result only") }
    else {
      if (-not (Test-SameResult $lastResult $candidateResult)) {
        [void] $reasons.Add("a different result from ${Last}: $(Format-Result $lastResult) became $(Format-Result $candidateResult)")
      }
      $percent = if ($lastMs -gt 0) { 100 * ($candidateMs - $lastMs) / $lastMs } else { 0 }
      $change = $percent.ToString('+0;-0;0', $invariant) + '%'
      if ($percent -gt $SlowerPercent) {
        [void] $reasons.Add(('{0:F0}% slower than {1}: {2:F1} ms, against {3:F1} ms ({4:F1} times)' -f $percent, $Last, $candidateMs, $lastMs, ($candidateMs / $lastMs)))
      }
    }
    $verdict = if (-not $reasons.Count) { 'ok' } elseif ($Explained -contains $n) { 'explained' } else { 'STOPS THE RELEASE' }
    Say ('{0,-20} {1,10} {2,10} {3,8} {4,10} {5,10}  {6}' -f $n,
      $(if ($lastAbsent) { '-' } else { $lastMs.ToString('F1', $invariant) }), $candidateMs.ToString('F1', $invariant), $change,
      $(if ($lastAbsent) { '-' } else { $lastMB.ToString('F1', $invariant) }), $candidateMB.ToString('F1', $invariant), $verdict)
    foreach ($r in $reasons) {
      if ($verdict -eq 'STOPS THE RELEASE') { [void] $stops.Add("${n}: $r") } else { [void] $notes.Add("$n (explained): $r") }
    }
  }
  Say
  foreach ($note in $notes) { Say "Note: $note" }
  Say ("Total CPU at the end: " + $endLoad.ToString('F1', $invariant) + "%; times from a machine that busy are noisier, and the sides share it alike")
  if ($stops.Count) {
    Say
    Say "STOP: $($stops.Count) reasons on $(@($stops | ForEach-Object { ($_ -split ':')[0] } | Sort-Object -Unique).Count) cases, until each is explained (then -Explained):"
    foreach ($s in $stops) { Say "  $s" }
  }
  else { Say "Nothing stops the release: no case is more than $SlowerPercent% slower than $Last or gives a different result." }
  if ($Out) { [IO.File]::WriteAllLines($Out, [string[]] $report.ToArray(), (New-Object Text.UTF8Encoding($false))) }
  $exitCode = if ($stops.Count) { 1 } else { 0 }
}
finally {
  foreach ($side in $sides) {
    if ($side.Process -and -not $side.Process.HasExited) {
      $side.Process.StandardInput.WriteLine('quit')
      if (-not $side.Process.WaitForExit(10000)) { $side.Process.Kill() }
    }
  }
  if (-not $keepWork) { Remove-Folder $Work }
}
exit $exitCode
