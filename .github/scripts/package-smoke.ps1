<#
.SYNOPSIS
  Runs kernel/tools/pack-nuget.ps1's smoke test on this machine's platform, from the packages it packed on Windows, and
  compares the bits Kerf.Sketching solved with Windows x64's (unit 19B, kernel/docs/ci.md).
.DESCRIPTION
  -Packages is the folder the CI's pack job uploads: the six packages, the smoke test's Program.cs and smoke.csproj as
  pack-nuget.ps1 wrote them, and windows-bits.txt, the solved bits every Windows run gave. Here the smoke test restores
  the packages into a package folder of its own, runs built for no runtime (the package's IL, byte for byte, from the
  app's folder) and published ReadyToRun for this platform's runtime identifier, and each run's solved bits must be
  Windows'. Written for Linux and macOS; it runs on Windows too.
#>
param(
  [Parameter(Mandatory)] [string] $Packages,
  [Parameter(Mandatory)] [string] $Work
)
$ErrorActionPreference = 'Stop'
$Packages = (Resolve-Path $Packages).Path
New-Item -ItemType Directory -Force $Work | Out-Null
$Work = (Resolve-Path $Work).Path
Copy-Item (Join-Path $Packages 'Program.cs'), (Join-Path $Packages 'smoke.csproj') $Work
Copy-Item (Join-Path $PSScriptRoot '../../global.json') $Work
$expected = (Get-Content -Raw (Join-Path $Packages 'windows-bits.txt')).Trim()

# Kerf's packages from the folder packed into alone, the rest from nuget.org, into a package folder of the smoke test's own
@"
<?xml version="1.0" encoding="utf-8"?>
<configuration>
  <config><add key="globalPackagesFolder" value="packages" /></config>
  <packageSources>
    <clear />
    <add key="release" value="$Packages" />
    <add key="nuget.org" value="https://api.nuget.org/v3/index.json" />
  </packageSources>
  <packageSourceMapping>
    <packageSource key="release"><package pattern="Kerf.*" /></packageSource>
    <packageSource key="nuget.org"><package pattern="*" /></packageSource>
  </packageSourceMapping>
</configuration>
"@ | Set-Content -Encoding utf8 (Join-Path $Work 'nuget.config')

$project = [xml] (Get-Content -Raw (Join-Path $Work 'smoke.csproj'))
$versions = @{}
foreach ($r in $project.Project.ItemGroup.PackageReference) { if ($r) { $versions[$r.Include] = $r.Version } }
if (-not $versions['Kerf.Modeling'] -or -not $versions['Kerf.Sketching']) { throw "smoke.csproj references $($versions.Keys -join ', '), not Kerf.Modeling and Kerf.Sketching" }
$kerf = @('Kerf.Kernel.Foundation', 'Kerf.Kernel.ModelingData', 'Kerf.Kernel.ModelingAlgorithms', 'Kerf.Kernel.DataExchange', 'Kerf.Modeling', 'Kerf.Sketching')
$env:KERF_SMOKE_SHOW = $kerf -join ','
$env:KERF_SMOKE_CHECK = $kerf -join ','
$env:KERF_SMOKE_MODELING = $versions['Kerf.Modeling']
$env:KERF_SMOKE_FROM = ''
$rid = [Runtime.InteropServices.RuntimeInformation]::RuntimeIdentifier
"On $rid ($([Runtime.InteropServices.RuntimeInformation]::OSDescription)), .NET $([Environment]::Version); Kerf.Modeling $($versions['Kerf.Modeling']), Kerf.Sketching $($versions['Kerf.Sketching'])"

# Each package's IL, to compare with what the app's folder holds
Add-Type -AssemblyName System.IO.Compression.FileSystem
function Get-PackageIl([string] $name) {
  $version = if ($name -eq 'Kerf.Sketching') { $versions['Kerf.Sketching'] } else { $versions['Kerf.Modeling'] }
  $zip = [IO.Compression.ZipFile]::OpenRead((Join-Path $Packages "$name.$version.nupkg"))
  try {
    $stream = $zip.GetEntry("lib/net10.0/$name.dll").Open()
    try { $memory = New-Object IO.MemoryStream; $stream.CopyTo($memory); , $memory.ToArray() } finally { $stream.Dispose() }
  }
  finally { $zip.Dispose() }
}

$bits = New-Object Collections.ArrayList
function Invoke-Smoke([string] $what, [scriptblock] $run) {
  $what
  $output = & $run
  $failed = $LASTEXITCODE
  $output
  if ($failed) { throw "the smoke test failed: $what" }
  $line = @($output | Where-Object { $_ -like 'Solved bits: *' })
  if ($line.Count -ne 1) { throw "the smoke test gave no solved bits: $what" }
  [void] $bits.Add(@{ What = $what; Bits = $line[0].Substring('Solved bits: '.Length) })
}

$env:KERF_SMOKE_EXPECT = 'IL'
Invoke-Smoke 'A project built for no runtime:' { dotnet run --project (Join-Path $Work 'smoke.csproj') -c Release -nologo }
foreach ($name in $kerf) {
  $built = [IO.File]::ReadAllBytes((Join-Path $Work "bin/Release/net10.0/$name.dll"))
  if ([Convert]::ToHexString([Security.Cryptography.SHA256]::HashData($built)) -ne [Convert]::ToHexString([Security.Cryptography.SHA256]::HashData((Get-PackageIl $name)))) {
    throw "$name in the app's folder isn't its package's IL"
  }
}
"  built for no runtime, the packages' IL byte for byte: $($kerf -join ', ')"

$published = Join-Path $Work 'published-readytorun'
dotnet publish (Join-Path $Work 'smoke.csproj') -c Release -nologo -v q -r $rid --self-contained false -p:PublishReadyToRun=true -o $published
if ($LASTEXITCODE) { throw "publishing the smoke test ReadyToRun for $rid failed" }
$env:KERF_SMOKE_EXPECT = 'ReadyToRun'
Invoke-Smoke "Published for $rid with PublishReadyToRun:" { & (Join-Path $published 'smoke') }

foreach ($b in $bits) { "  $($b.What) $($b.Bits)" }
"  Windows x64 (pack-nuget.ps1, every run): $expected"
$differ = @($bits | Where-Object { $_.Bits -ne $expected })
if ($differ) { throw "Kerf.Sketching's solved numbers on $rid differ from Windows x64's: $(($differ | ForEach-Object { "$($_.What) $($_.Bits)" }) -join '; ')" }
"Kerf.Sketching solved the same numbers on $rid as on Windows x64, to the bit, in all $($bits.Count) runs: $expected"
Remove-Item Env:KERF_SMOKE_EXPECT, Env:KERF_SMOKE_FROM, Env:KERF_SMOKE_SHOW, Env:KERF_SMOKE_CHECK, Env:KERF_SMOKE_MODELING -ErrorAction SilentlyContinue
