<#
.SYNOPSIS
  Packs Kerf: the kernel's four assemblies and the modelling layer over them, and Kerf.Sketching, the constraint solver
  over the modelling layer, as NuGet packages, ready for nuget.org.
.DESCRIPTION
  Kerf.Kernel.Foundation, Kerf.Kernel.ModelingData, Kerf.Kernel.ModelingAlgorithms and Kerf.Kernel.DataExchange, then the modelling layer,
  Kerf.Modeling, which calls the kernel directly (unit 10B: no native code, no forwarding layer), in Release with symbol
  packages, each depending on the one below at the same version. The repository's committed HEAD is copied (git
  archive) into a work folder and built there, so nothing is written into the checkout.

  Kerf.Sketching (sketching/) is versioned with Kerf from 0.8.0 (decision 2538): its VersionPrefix, kept equal to
  Kerf's, and -SketchingSuffix for a label of its own. It is packed with the five by default, or without them (-Packages Sketching), or they without it
  (-Packages Kerf). It depends on Kerf.Modeling, and that dependency is always a version that exists (decision 2497):
  packed with the five, the Kerf.Modeling packed with it; packed alone, the version -SketchingDependsOn names, which is
  required and must be found before anything is built, in -DependencySource or on nuget.org. Never a label carried over:
  a VersionSuffix given to dotnet reaches Kerf.Modeling's build too, so Kerf.Sketching takes its own label as
  KerfSketchingVersionSuffix, and sketching/Directory.Build.props refuses to pack a dependency other than
  KerfSketchingDependsOn's. Each package's dependencies are read back from its nuspec as well.

  Each package carries IL only (decision 2537): its assembly in lib/net10.0, IL only and for any CPU, which .NET loads
  on every platform, with the XML docs, and nothing for a platform of its own. 0.7.0's packages also carried a ReadyToRun
  build for win-x64 in runtimes/win-x64/lib/net10.0 (unit 16A, decision 2466), and 0.3.0 to 0.6.0 that build alone, in
  lib, which Linux and macOS refused. An application that wants the startup ReadyToRun gives compiles Kerf with itself
  when it publishes (PublishReadyToRun); docs/performance.md has the figures. Each project is built and packed without
  building again.

  Each package is then read back: it must hold exactly the files expected, its assembly IL only for any CPU and the
  file built, naming the symbol file the symbol package carries. Then the packages are checked as a consumer gets them:
  a new console project restores Kerf.Modeling from the output folder (and nuget.org), into a package folder of its own
  so no cached copy stands in, and runs a smoke test: a filleted, drilled box written to STEP and glTF and read back,
  with no native library in its output. The smoke test says which file each Kerf assembly was loaded from and whether it
  is ReadyToRun: it must be the package's IL, from the app's own folder, in a project built for no runtime, a file-based
  app (dotnet run smoke.cs) and a project built for win-x64. Builds for linux-x64 and osx-arm64 must get the same IL,
  byte for byte, and are run here too, on Windows x64's runtime, as this machine has neither Linux nor macOS. Last, the
  smoke test is published for win-x64 with PublishReadyToRun, as an application wanting the startup back would be: the
  Kerf assemblies it publishes must be ReadyToRun for x64, compiled from the package's IL (they name its symbol file),
  and it must load them.

  With Kerf.Sketching, the smoke test also restores it with the Kerf.Modeling it depends on, which must be the version
  meant, solves a 40 x 20 rectangle drawn roughly and makes its face (800 mm2) and solves a slot; the solved numbers must
  be the same to the bit in every run, the JIT's and the ReadyToRun publish's alike (decision 2482). Kerf.Sketching gets
  the same checks as the five. Packed alone, the five come from the Kerf.Modeling it depends on and their builds aren't
  checked, only listed.
.PARAMETER Suffix
  A prerelease label after the Kerf projects' VersionPrefix (kernel/ and modeling/Directory.Build.props, which must
  agree): preview.1 gives, say, 0.7.0-preview.1. Without it, the release. Not with -Packages Sketching.
.PARAMETER Packages
  All (the default): the five Kerf packages and Kerf.Sketching. Kerf: the five alone. Sketching: Kerf.Sketching alone,
  against an existing Kerf.Modeling (-SketchingDependsOn).
.PARAMETER SketchingSuffix
  Kerf.Sketching's prerelease label, after its own VersionPrefix (sketching/Directory.Build.props): preview.2 gives, say,
  0.8.0-preview.2. Without it, Kerf.Sketching's release.
.PARAMETER SketchingDependsOn
  The Kerf.Modeling version Kerf.Sketching depends on. Required with -Packages Sketching, where it must exist in
  -DependencySource or on nuget.org, and be a build of this checkout's Kerf.Modeling VersionPrefix (Kerf.Sketching is
  compiled against this checkout's Kerf.Modeling); 0.7.0, say, for a solver preview against published Kerf. Packed with
  the five, Kerf.Sketching depends on the Kerf.Modeling packed with it, and this may only repeat that version.
.PARAMETER DependencySource
  With -Packages Sketching: a package folder (or feed) holding the Kerf.Modeling -SketchingDependsOn names, and the
  packages it depends on, where they aren't on nuget.org. Kerf's packages are restored from it alone when it is given.
.PARAMETER Out
  The folder for the packages; nuget-release\<version> beside the repository if not given (Kerf's version, or
  Kerf.Sketching-<its version> with -Packages Sketching).
.PARAMETER Work
  A folder for the copies and the build; a new temporary folder if not given.
.PARAMETER SkipVerify
  Don't run the smoke test (the packages are still read back).
.PARAMETER PublicSource
  Where the smoke test's packages other than Kerf's come from (the ReadyToRun publish's crossgen2 package): nuget.org
  by default. On a machine without the network, a folder holding them, such as the global packages folder
  ($env:USERPROFILE\.nuget\packages), which NuGet reads as a folder feed.
#>
param(
  [string] $Suffix = '',
  [ValidateSet('All', 'Kerf', 'Sketching')] [string] $Packages = 'All',
  [string] $SketchingSuffix = '',
  [string] $SketchingDependsOn = '',
  [string] $DependencySource = '',
  [string] $Out = '',
  [string] $Work = (Join-Path ([IO.Path]::GetTempPath()) ('occtnet-pack-' + [guid]::NewGuid().ToString('N'))),
  [switch] $SkipVerify,
  [string] $PublicSource = 'https://api.nuget.org/v3/index.json'
)
$ErrorActionPreference = 'Stop'
$withKerf = $Packages -ne 'Sketching'
$withSketching = $Packages -ne 'Kerf'
$label = '[0-9A-Za-z-]+(\.[0-9A-Za-z-]+)*'
foreach ($s in @($Suffix, $SketchingSuffix)) { if ($s -and $s -notmatch "^$label$") { throw "'$s' isn't a SemVer prerelease label" } }
if (-not $withKerf -and $Suffix) { throw "-Suffix labels Kerf's five packages, which -Packages Sketching doesn't pack: name the Kerf.Modeling meant with -SketchingDependsOn" }
if (-not $withSketching -and ($SketchingSuffix -or $SketchingDependsOn -or $DependencySource)) { throw "-Packages Kerf doesn't pack Kerf.Sketching: -SketchingSuffix, -SketchingDependsOn and -DependencySource are for it" }
if ($withKerf -and $DependencySource) { throw "-DependencySource is for -Packages Sketching: packed with the five, Kerf.Sketching depends on the Kerf.Modeling packed with it" }

# A project's VersionPrefix, from its folder's Directory.Build.props
function Get-VersionPrefix([string] $folder) {
  $props = [xml](Get-Content (Join-Path $PSScriptRoot "..\..\$folder\Directory.Build.props") -Raw)
  @($props.Project.PropertyGroup | ForEach-Object { $_.VersionPrefix } | Where-Object { $_ })[0]
}
# Kerf's version is the projects' VersionPrefix, which kernel/ and modeling/ must agree on, and the label after it
$prefixes = @('kernel', 'modeling') | ForEach-Object { Get-VersionPrefix $_ }
if (-not $prefixes[0] -or $prefixes[0] -ne $prefixes[1]) { throw "kernel's VersionPrefix ($($prefixes[0])) and modeling's ($($prefixes[1])) must be set and agree" }
$version = "$($prefixes[0])$(if ($Suffix) { "-$Suffix" })"
# The label Kerf's projects are built with: Kerf's own, or packing Kerf.Sketching alone, the dependency's (decision 2497)
$buildSuffix = $Suffix
if ($withSketching) {
  $sketchingPrefix = Get-VersionPrefix 'sketching'
  if (-not $sketchingPrefix) { throw "sketching's VersionPrefix must be set" }
  $sketchingVersion = "$sketchingPrefix$(if ($SketchingSuffix) { "-$SketchingSuffix" })"
  if ($withKerf) {
    if ($SketchingDependsOn -and $SketchingDependsOn -ne $version) {
      throw "Packed with Kerf $version, Kerf.Sketching depends on the Kerf.Modeling packed with it, not -SketchingDependsOn $SketchingDependsOn; to depend on another, pack it alone (-Packages Sketching)"
    }
    $dependsOn = $version
  }
  else {
    if (-not $SketchingDependsOn) { throw "Packed alone, Kerf.Sketching needs -SketchingDependsOn: the Kerf.Modeling version it is to depend on, in -DependencySource or on nuget.org" }
    if (-not ($SketchingDependsOn -match "^(\d+\.\d+\.\d+)(-($label))?$")) { throw "-SketchingDependsOn $SketchingDependsOn isn't a version" }
    if ($Matches[1] -ne $prefixes[0]) {
      throw "-SketchingDependsOn $SketchingDependsOn isn't a build of Kerf.Modeling $($prefixes[0]), which Kerf.Sketching is compiled against in this checkout: pack it from a checkout whose Kerf is $($Matches[1])"
    }
    $buildSuffix = $Matches[3]
    $dependsOn = $SketchingDependsOn
    # The dependency must exist before anything is built: in -DependencySource's folder, or on nuget.org
    $found = if ($DependencySource -and (Test-Path $DependencySource)) {
      $DependencySource = (Resolve-Path $DependencySource).Path
      (Test-Path (Join-Path $DependencySource "Kerf.Modeling.$dependsOn.nupkg")) -or (Test-Path (Join-Path $DependencySource "kerf.modeling\$($dependsOn.ToLowerInvariant())"))
    }
    elseif ($DependencySource) { $true } # a feed: its restore says
    else {
      [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
      @((Invoke-RestMethod 'https://api.nuget.org/v3-flatcontainer/kerf.modeling/index.json').versions) -contains $dependsOn.ToLowerInvariant()
    }
    if (-not $found) { throw "Kerf.Modeling $dependsOn isn't in $(if ($DependencySource) { $DependencySource } else { 'nuget.org' }): Kerf.Sketching may only depend on a version that exists" }
  }
  "Kerf.Sketching $sketchingVersion, depending on Kerf.Modeling $dependsOn"
}
if (-not $Out) { $Out = Join-Path $PSScriptRoot "..\..\..\nuget-release\$(if ($withKerf) { $version } else { "Kerf.Sketching-$sketchingVersion" })" }

function Export-Checkout([string] $checkout, [string] $to) {
  New-Item -ItemType Directory -Force $to | Out-Null
  $archive = "$to.tar"
  git -C $checkout archive --format=tar -o $archive HEAD
  if ($LASTEXITCODE) { throw "git archive of $checkout failed" }
  tar -xf $archive -C $to
  if ($LASTEXITCODE) { throw "extracting $archive failed" }
  (git -C $checkout rev-parse --short HEAD).Trim()
}

New-Item -ItemType Directory -Force $Work, $Out | Out-Null
$Work = (Resolve-Path $Work).Path
$repo = Join-Path $Work 'kerf'
$commit = Export-Checkout (Join-Path $PSScriptRoot '..\..') $repo
$occt = Join-Path $repo 'kernel'
$b3d = Join-Path $repo 'modeling'
$sketching = Join-Path $repo 'sketching'
"Kerf $commit"

# What an assembly's headers say, read by hand as Windows PowerShell's .NET Framework has no PEReader: the PE machine
# (0x14C for IL that runs on any CPU, 0x8664 for x64), PE32 or PE32+, the CLI header's flags (ILONLY 0x1, 32BITREQUIRED
# 0x2), whether its ManagedNativeHeader directory holds a ReadyToRun header, and the symbol file it names (CodeView)
function Get-PeHeader([byte[]] $b) {
  $pe = [BitConverter]::ToInt32($b, 0x3C)
  $sections = [BitConverter]::ToUInt16($b, $pe + 6)
  $optional = $pe + 24
  $optionalSize = [BitConverter]::ToUInt16($b, $pe + 20)
  $magic = [BitConverter]::ToUInt16($b, $optional)
  $directories = $optional + $(if ($magic -eq 0x20B) { 112 } else { 96 })
  $offsetOf = {
    param([int] $rva)
    for ($i = 0; $i -lt $sections; $i++) {
      $section = $optional + $optionalSize + 40 * $i
      $va = [BitConverter]::ToInt32($b, $section + 12)
      $size = [BitConverter]::ToInt32($b, $section + 8)
      if ($rva -ge $va -and $rva -lt $va + $size) { return $rva - $va + [BitConverter]::ToInt32($b, $section + 20) }
    }
    -1
  }
  $cli = & $offsetOf ([BitConverter]::ToInt32($b, $directories + 14 * 8))
  $nativeRva = [BitConverter]::ToInt32($b, $cli + 64)
  $readyToRun = $nativeRva -gt 0 -and [BitConverter]::ToUInt32($b, (& $offsetOf $nativeRva)) -eq 0x00525452 # 'RTR'
  $symbols = ''
  $debug = & $offsetOf ([BitConverter]::ToInt32($b, $directories + 6 * 8))
  for ($d = 0; $debug -ge 0 -and $d -lt [BitConverter]::ToInt32($b, $directories + 6 * 8 + 4) / 28; $d++) {
    $entry = $debug + 28 * $d
    if ([BitConverter]::ToInt32($b, $entry + 12) -eq 2) {
      $data = [BitConverter]::ToInt32($b, $entry + 24)
      # The symbol file's id, the first 20 bytes of a portable PDB's #Pdb stream: the GUID after 'RSDS', and the entry's stamp
      $symbols = [BitConverter]::ToString($b, $data + 4, 16).Replace('-', '') + [BitConverter]::ToString($b, $entry + 4, 4).Replace('-', '')
      break
    }
  }
  [pscustomobject]@{
    Machine = [int] [BitConverter]::ToUInt16($b, $pe + 4); Pe32Plus = $magic -eq 0x20B
    CorFlags = [int] [BitConverter]::ToUInt32($b, $cli + 16); ReadyToRun = $readyToRun; Symbols = $symbols
  }
}

# IL only, for any CPU: what .NET loads on every platform, and all a package carries (decision 2537)
function Test-IlOnly($h) { $h.Machine -eq 0x14C -and -not $h.Pe32Plus -and ($h.CorFlags -band 3) -eq 1 -and -not $h.ReadyToRun }
# ReadyToRun for win-x64: what an application's PublishReadyToRun makes of that IL
function Test-ReadyToRunX64($h) { $h.Machine -eq 0x8664 -and $h.Pe32Plus -and $h.ReadyToRun }

$commit =(git -C $PSScriptRoot rev-parse HEAD).Trim()
$properties = @('-c', 'Release', '-nologo', "-p:VersionSuffix=$buildSuffix", '-p:ContinuousIntegrationBuild=true', "-p:RepositoryCommit=$commit")
$b3dProperties = @("-p:KerfKernelRoot=$occt/")
# Kerf.Sketching's own label, and the Kerf.Modeling it must depend on, which its pack checks (decision 2497)
$sketchingProperties = $b3dProperties + @("-p:KerfModelingRoot=$b3d/", "-p:KerfSketchingVersionSuffix=$SketchingSuffix", "-p:KerfSketchingDependsOn=$dependsOn")
# Each package's documents, beside its assembly and XML docs: every file it carries is one of these or NuGet's own
$kernelDocuments = @('CHANGELOG.md', 'LICENSE', 'NOTICE', 'OCCT_LGPL_EXCEPTION.txt', 'README.md', 'THIRD-PARTY-NOTICES.md')
$modelingDocuments = @('CHANGELOG.md', 'NOTICE', 'README.md', 'THIRD-PARTY-NOTICES.md', 'licenses/OCCT-LGPL-2.1.txt', 'licenses/OCCT-LGPL-exception.txt', 'licenses/build123d-Apache-2.0.txt')
$sketchingDocuments = @('CHANGELOG.md', 'LICENSE', 'NOTICE', 'README.md', 'THIRD-PARTY-NOTICES.md')
$projects = @(
  if ($withKerf) {
    foreach ($p in 'Kerf.Kernel.Foundation', 'Kerf.Kernel.ModelingData', 'Kerf.Kernel.ModelingAlgorithms', 'Kerf.Kernel.DataExchange') {
      @{ Name = $p; Path = (Join-Path $occt "src/$p/$p.csproj"); Extra = @(); Version = $version; Documents = $kernelDocuments }
    }
    foreach ($p in 'Kerf.Modeling') {
      @{ Name = $p; Path = (Join-Path $b3d "src/$p/$p.csproj"); Extra = $b3dProperties; Version = $version; Documents = $modelingDocuments }
    }
  }
  if ($withSketching) {
    @{ Name = 'Kerf.Sketching'; Path = (Join-Path $sketching 'src/Kerf.Sketching/Kerf.Sketching.csproj'); Extra = $sketchingProperties; Version = $sketchingVersion; Documents = $sketchingDocuments }
  }
)
foreach ($p in $projects) {
  dotnet build $p.Path @properties @($p.Extra)
  if ($LASTEXITCODE) { throw "building $($p.Name) failed" }
  $p.Target = (dotnet msbuild $p.Path -nologo -getProperty:TargetPath -p:Configuration=Release "-p:VersionSuffix=$buildSuffix" @($p.Extra)).Trim()
  $h = Get-PeHeader ([IO.File]::ReadAllBytes($p.Target))
  if (-not (Test-IlOnly $h)) { throw ("$($p.Target) isn't IL only for any CPU: machine 0x{0:X}, CLI flags 0x{1:X}" -f $h.Machine, $h.CorFlags) }
  $p.Symbols = $h.Symbols
}
foreach ($p in $projects) {
  dotnet pack $p.Path @properties @($p.Extra) --no-build -o $Out
  if ($LASTEXITCODE) { throw "packing $($p.Name) failed" }
}
$Out = (Resolve-Path $Out).Path

# Each package read back: what it carries, and which build each assembly is
Add-Type -AssemblyName System.IO.Compression.FileSystem
function Read-Entry($zip, [string] $path) {
  $entry = $zip.GetEntry($path)
  if (-not $entry) { return $null }
  $stream = $entry.Open()
  try { $memory = New-Object IO.MemoryStream; $stream.CopyTo($memory); , $memory.ToArray() } finally { $stream.Dispose() }
}
function Get-Hash([byte[]] $bytes) { [BitConverter]::ToString([Security.Cryptography.SHA256]::Create().ComputeHash($bytes)) }
foreach ($p in $projects) {
  $zip = [IO.Compression.ZipFile]::OpenRead((Join-Path $Out "$($p.Name).$($p.Version).nupkg"))
  try {
    # Its dependencies on Kerf's packages: each kernel package on the ones below it, Kerf.Modeling on the kernel's, all at
    # the version packed with them; Kerf.Sketching on Kerf.Modeling alone, at the version meant (decision 2497)
    $nuspecEntry = $zip.GetEntry("$($p.Name).nuspec")
    $reader = New-Object IO.StreamReader($nuspecEntry.Open())
    try { $nuspec = [xml] $reader.ReadToEnd() } finally { $reader.Dispose() }
    $kerfDependencies = @($nuspec.package.metadata.dependencies.group.dependency | Where-Object { $_ -and $_.id -like 'Kerf.*' } | ForEach-Object { "$($_.id) $($_.version)" })
    if ($nuspec.package.metadata.version -ne $p.Version) { throw "$($p.Name)'s package says it is $($nuspec.package.metadata.version), not $($p.Version)" }
    $wrong = if ($p.Name -eq 'Kerf.Sketching') { if (Compare-Object @("Kerf.Modeling $dependsOn") $kerfDependencies) { 'not Kerf.Modeling ' + $dependsOn + ' alone' } }
    else { @($kerfDependencies | Where-Object { $_ -notlike "* $version" }) -join ', ' }
    if ($wrong) { throw "$($p.Name)'s package depends on $($kerfDependencies -join ', '): $wrong" }
    "$($p.Name) $($p.Version): depends on $(if ($kerfDependencies) { $kerfDependencies -join ', ' } else { 'no Kerf package' })"
    # Exactly the files expected: the IL and its XML docs in lib, the documents, and NuGet's own; nothing in runtimes or
    # any other folder for a platform (decision 2537)
    $lib = "lib/net10.0/$($p.Name)"
    $expected = @("$lib.dll", "$lib.xml") + $p.Documents + @("$($p.Name).nuspec", '_rels/.rels', '[Content_Types].xml')
    $files = @($zip.Entries | ForEach-Object { $_.FullName } | Where-Object { $_ -notmatch '^package/services/metadata/core-properties/[^/]+\.psmdcp$' })
    if (Compare-Object $expected $files) { throw "$($p.Name)'s package carries $($files -join ', '), not $($expected -join ', ')" }
    $il = Read-Entry $zip "$lib.dll"
    $h = Get-PeHeader $il
    if (-not (Test-IlOnly $h)) { throw "$lib.dll in its package isn't IL only for any CPU" }
    if ((Get-Hash $il) -ne (Get-Hash ([IO.File]::ReadAllBytes($p.Target)))) { throw "$lib.dll in its package isn't the IL build" }
    "$($p.Name): the $($files.Count) files expected, and NuGet's properties; lib IL only, machine 0x14C, PE32, CLI flags 0x$('{0:X}' -f $h.CorFlags), naming symbols $($h.Symbols)"
  }
  finally { $zip.Dispose() }
  $symbols = [IO.Compression.ZipFile]::OpenRead((Join-Path $Out "$($p.Name).$($p.Version).snupkg"))
  try {
    $expected = @("lib/net10.0/$($p.Name).pdb", "$($p.Name).nuspec", '_rels/.rels', '[Content_Types].xml')
    $files = @($symbols.Entries | ForEach-Object { $_.FullName } | Where-Object { $_ -notmatch '^package/services/metadata/core-properties/[^/]+\.psmdcp$' })
    if (Compare-Object $expected $files) { throw "$($p.Name)'s symbol package carries $($files -join ', '), not $($expected -join ', ')" }
    $pdb = Read-Entry $symbols "lib/net10.0/$($p.Name).pdb"
    if (-not $pdb) { throw "$($p.Name)'s symbol package has no lib/net10.0/$($p.Name).pdb" }
    if ([BitConverter]::ToString($pdb).Replace('-', '').IndexOf($p.Symbols) -lt 0) {
      throw "$($p.Name)'s symbol package doesn't hold the symbols its assemblies name ($($p.Symbols))"
    }
  }
  finally { $symbols.Dispose() }
}

if (-not $SkipVerify) {
  $smoke = Join-Path $Work 'smoke'
  New-Item -ItemType Directory -Force $smoke | Out-Null
  # The SDK Kerf builds with, outside the checkout too
  Copy-Item (Join-Path $repo 'global.json') $smoke
  # Kerf's packages from the folder packed into alone; packing Kerf.Sketching alone, the rest of Kerf's from
  # -DependencySource, or nuget.org: a local folder may hold a version nuget.org has too
  $patterns = [ordered] @{}
  if ($withKerf) { $patterns['release'] = @('Kerf.*'); $patterns['nuget.org'] = @('*') }
  else {
    $patterns['release'] = @('Kerf.Sketching')
    if ($DependencySource) { $patterns['dependency'] = @('Kerf.*'); $patterns['nuget.org'] = @('*') }
    else { $patterns['nuget.org'] = @('Kerf.*', '*') }
  }
  $mapping = @(foreach ($key in $patterns.Keys) {
      $each = @($patterns[$key] | ForEach-Object { '<package pattern="' + $_ + '" />' }) -join ''
      "    <packageSource key=`"$key`">$each</packageSource>"
    }) -join "`r`n"
  @"
<?xml version="1.0" encoding="utf-8"?>
<configuration>
  <config><add key="globalPackagesFolder" value="packages" /></config>
  <packageSources>
    <clear />
    <add key="release" value="$Out" />
$(if ($DependencySource) { "    <add key=`"dependency`" value=`"$DependencySource`" />`r`n" })    <add key="nuget.org" value="$PublicSource" />
  </packageSources>
  <packageSourceMapping>
$mapping
  </packageSourceMapping>
</configuration>
"@ | Set-Content -Encoding utf8 (Join-Path $smoke 'nuget.config')
  $references = @(if ($withKerf) { "    <PackageReference Include=`"Kerf.Modeling`" Version=`"$version`" />" }
    if ($withSketching) { "    <PackageReference Include=`"Kerf.Sketching`" Version=`"$sketchingVersion`" />" }) -join "`r`n"
  @"
<Project Sdk="Microsoft.NET.Sdk">
  <PropertyGroup>
    <OutputType>Exe</OutputType>
    <TargetFramework>net10.0</TargetFramework>
    <Nullable>enable</Nullable>
    <ImplicitUsings>enable</ImplicitUsings>
  </PropertyGroup>
  <ItemGroup>
$references
  </ItemGroup>
</Project>
"@ | Set-Content -Encoding utf8 (Join-Path $smoke 'smoke.csproj')
  $usings = @'
using System.Reflection;
using System.Reflection.PortableExecutable;
using System.Runtime.Loader;
using Kerf.Modeling;

'@
  $kerfTest = @'
Part cube = new Box(10, 10, 10);
Part rounded = Operations.Fillet(cube, cube.Edges(), 1).Value;
Part part = rounded - new Cylinder(2, 20);
var step = new MemoryStream();
if (!Exporters3D.ExportStep(part, step).IsSuccess) throw new Exception("STEP export failed");
step.Position = 0;
var fromStep = Importers.ImportStep(step).Value;
if (Math.Abs(fromStep.Volume - part.Volume) > 1e-6 * part.Volume) throw new Exception($"STEP volume {fromStep.Volume} for {part.Volume}");
var gltf = new MemoryStream();
if (!Exporters3D.ExportGltf(part, gltf, new Kerf.Exchange.GltfWriteOptions { Binary = true }).IsSuccess) throw new Exception("glTF export failed");
gltf.Position = 0;
var fromGltf = Importers.ImportGltf(gltf).Value;
if (fromGltf.Faces().Count == 0) throw new Exception("glTF read back no faces");

'@
  # Kerf.Sketching: a rectangle and a slot drawn roughly and solved, the rectangle made a face; the solved numbers'
  # bits are printed, for the script to compare between builds (decision 2482)
  $sketchingTest = @'
var rectangle = new Kerf.Sketching.ConstrainedSketch(Kerf.Geometry.Frame3D.XY)
    .Line("bottom", new(0, 0), new(38, 1)).Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21)).Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40).Length("height", "left", 20).Fix("origin", "bottom.start");
var slot = new Kerf.Sketching.ConstrainedSketch(Kerf.Geometry.Frame3D.XY)
    .Line("bottom", new(1, -4), new(29, -5)).Arc("right", new(31, 1), new(29, -5), new(30, 6))
    .Line("top", new(30, 6), new(0, 4)).Arc("left", new(0, 0), new(0, 4), new(1, -4))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Tangent("t1", "bottom.end", "right.start").Tangent("t2", "right.end", "top.start")
    .Tangent("t3", "top.end", "left.start").Tangent("t4", "left.end", "bottom.start")
    .Horizontal("level", "bottom").Equal("same", "left", "right").Fix("origin", "left.center")
    .Radius("radius", "left", 5).Distance("centres", "left.center", "right.center", 30);
var solvedNumbers = new List<double>();
foreach (var (what, sketch, area) in new[] { ("rectangle", rectangle, 800.0), ("slot", slot, 300 + 25 * Math.PI) })
{
    var solved = sketch.Solve();
    if (!solved.TryGetValue(out var solution)) throw new Exception($"the {what} didn't solve: {solved.Error}");
    foreach (var entity in solution.Entities)
        solvedNumbers.AddRange(entity switch
        {
            Kerf.Sketching.SketchPoint p => [p.Position.X, p.Position.Y],
            Kerf.Sketching.SketchLine l => [l.Start.X, l.Start.Y, l.End.X, l.End.Y],
            Kerf.Sketching.SketchCircle c => [c.Center.X, c.Center.Y, c.Radius],
            Kerf.Sketching.SketchArc a => [a.Center.X, a.Center.Y, a.Start.X, a.Start.Y, a.End.X, a.End.Y],
            _ => throw new Exception($"an entity of type {entity.GetType()}"),
        });
    Sketch face = Operations.FillOutline(solution.Edges().Select(e => (Kerf.Topology.IShape)e.Edge)).Value;
    if (Math.Abs(face.Area - area) > 1e-9 * area) throw new Exception($"the {what}'s face is {face.Area} mm2, not {area}");
    Console.WriteLine($"Kerf.Sketching: the {what} solved in {solution.Iterations} steps to within {solution.MaximumResidual:G3} mm; its face is {face.Area:F6} mm2");
}
var corner = rectangle.Solve().Value.Position("top.start");
if (Math.Abs(corner.X - 40) > 1e-9 || Math.Abs(corner.Y - 20) > 1e-9) throw new Exception($"the rectangle's top left corner is at ({corner.X:R}, {corner.Y:R}), not (40, 20)");
var solvedBits = System.Security.Cryptography.SHA256.HashData(solvedNumbers.SelectMany(n => BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(n))).ToArray());
Console.WriteLine($"Solved bits: {Convert.ToHexString(solvedBits)}");

'@
  $checks = @'
// Which file each Kerf assembly came from, and what its headers say: KERF_SMOKE_EXPECT is ReadyToRun or IL, and
// KERF_SMOKE_FROM the folder, under the app's, it must come from, for those in KERF_SMOKE_CHECK; the others in
// KERF_SMOKE_SHOW are listed. KERF_SMOKE_MODELING is the Kerf.Modeling version that must have been restored.
var expectReadyToRun = Environment.GetEnvironmentVariable("KERF_SMOKE_EXPECT") == "ReadyToRun";
var expectFrom = Environment.GetEnvironmentVariable("KERF_SMOKE_FROM") ?? "";
var check = (Environment.GetEnvironmentVariable("KERF_SMOKE_CHECK") ?? "").Split(',');
foreach (var name in (Environment.GetEnvironmentVariable("KERF_SMOKE_SHOW") ?? "").Split(','))
{
    var assembly = AssemblyLoadContext.Default.LoadFromAssemblyName(new AssemblyName(name));
    using var pe = new PEReader(File.OpenRead(assembly.Location));
    var readyToRun = pe.PEHeaders.CorHeader!.ManagedNativeHeaderDirectory.Size > 0;
    var from = Path.GetRelativePath(AppContext.BaseDirectory, Path.GetDirectoryName(assembly.Location)!);
    var informational = assembly.GetCustomAttribute<AssemblyInformationalVersionAttribute>()?.InformationalVersion ?? "";
    Console.WriteLine($"  {name} {informational.Split('+')[0]}: {(readyToRun ? "ReadyToRun" : "IL only")}, machine {pe.PEHeaders.CoffHeader.Machine}, CLI flags {pe.PEHeaders.CorHeader.Flags}, from {assembly.Location}");
    if (name == "Kerf.Modeling" && informational.Split('+')[0] != Environment.GetEnvironmentVariable("KERF_SMOKE_MODELING")) throw new Exception($"Kerf.Modeling {informational} was restored, not {Environment.GetEnvironmentVariable("KERF_SMOKE_MODELING")}");
    if (!check.Contains(name)) continue;
    if (readyToRun != expectReadyToRun) throw new Exception($"{name} loaded {(readyToRun ? "ReadyToRun" : "IL only")}, not {(expectReadyToRun ? "ReadyToRun" : "IL only")}");
    if (!string.Equals(from.TrimEnd('.'), expectFrom, StringComparison.OrdinalIgnoreCase)) throw new Exception($"{name} loaded from {from}, not {(expectFrom == "" ? "the app's folder" : expectFrom)}");
}
// A second copy, as a host's plug-in has, from bytes and so compiled by the JIT, beside this one (decision 1890)
var secondCopy = new SecondCopy().FromBytes(typeof(SecondCopy).Assembly.Location);
var secondVolume = (double)secondCopy.GetType("SecondCopy")!.GetMethod("Volume")!.Invoke(null, null)!;
if (Math.Abs(secondVolume - SecondCopy.Volume()) > 1e-6) throw new Exception($"a second copy's volume is {secondVolume}");
Console.WriteLine($"Smoke test passed: volume {part.Volume:F6}, STEP {step.Length} bytes, glTF {gltf.Length} bytes, and a second copy works");

sealed class SecondCopy() : AssemblyLoadContext("second copy", isCollectible: true)
{
    public static double Volume()
    {
        Part cube = new Box(10, 10, 10);
        return (Operations.Fillet(cube, cube.Edges(), 1).Value - new Cylinder(2, 20)).Volume;
    }

    public System.Reflection.Assembly FromBytes(string path)
    {
        using var image = new MemoryStream(File.ReadAllBytes(path));
        return LoadFromStream(image);
    }

    // The file the default context loaded, whichever build that is
    protected override System.Reflection.Assembly? Load(AssemblyName name)
        => name.Name!.StartsWith("Kerf.", StringComparison.Ordinal) ? FromBytes(Default.LoadFromAssemblyName(name).Location) : null;
}
'@
  # Packing Kerf.Sketching alone, the five are the dependency's, and Kerf.Modeling's version is checked rather than its build
  $program = $usings + $kerfTest + $(if ($withSketching) { $sketchingTest } else { '' }) + $checks
  $program | Set-Content -Encoding utf8 (Join-Path $smoke 'Program.cs')
  $env:KERF_SMOKE_SHOW = @('Kerf.Kernel.Foundation', 'Kerf.Kernel.ModelingData', 'Kerf.Kernel.ModelingAlgorithms', 'Kerf.Kernel.DataExchange', 'Kerf.Modeling') + @(if ($withSketching) { 'Kerf.Sketching' }) -join ','
  $env:KERF_SMOKE_CHECK = @($projects | ForEach-Object { $_.Name }) -join ','
  $env:KERF_SMOKE_MODELING = if ($withKerf) { $version } else { $dependsOn }
  # Each run's output, shown, and the bits of the numbers Kerf.Sketching solved, which every build must give alike
  $bits = New-Object Collections.ArrayList
  function Invoke-Smoke([string] $what, [scriptblock] $run) {
    $what
    $output = & $run
    $failed = $LASTEXITCODE
    $output
    if ($failed) { throw "the smoke test failed: $what" }
    if ($withSketching) {
      $line = @($output | Where-Object { $_ -like 'Solved bits: *' })
      if ($line.Count -ne 1) { throw "the smoke test gave no solved bits: $what" }
      [void] $bits.Add(@{ What = $what; Bits = $line[0].Substring('Solved bits: '.Length) })
    }
  }
  # Every Kerf assembly an app's folder holds is its package's IL, byte for byte
  function Test-PackageIl([string] $bin, [string] $what) {
    foreach ($p in $projects) {
      $built = [IO.File]::ReadAllBytes((Join-Path $bin "$($p.Name).dll"))
      if (-not (Test-IlOnly (Get-PeHeader $built)) -or (Get-Hash $built) -ne (Get-Hash ([IO.File]::ReadAllBytes($p.Target)))) { throw "$($p.Name) $what isn't lib's IL" }
    }
    "  $what, lib's IL byte for byte: $(@($projects | ForEach-Object { $_.Name }) -join ', ')"
  }
  # Built for no runtime: the IL, from the app's own folder, on every platform
  $env:KERF_SMOKE_EXPECT = 'IL'
  $env:KERF_SMOKE_FROM = ''
  Invoke-Smoke 'A project built for no runtime:' { dotnet run --project (Join-Path $smoke 'smoke.csproj') -c Release -nologo }
  Test-PackageIl (Join-Path $smoke 'bin/Release/net10.0') 'built for no runtime'
  $native = Get-ChildItem -Recurse (Join-Path $smoke 'bin') -Include 'b3docct.dll', 'TK*.dll'
  if ($native) { throw "native libraries in the smoke test's output: $($native.Name -join ', ')" }
  # The same as a file-based app, which is built for no runtime too, beside the project rather than in it; as the guide
  # has one, without the native compiler's package
  $file = Join-Path $Work 'smoke-file'
  New-Item -ItemType Directory -Force $file | Out-Null
  Copy-Item (Join-Path $smoke 'nuget.config'), (Join-Path $smoke 'global.json') $file
  $directives = @(if ($withKerf) { "#:package Kerf.Modeling@$version" }
    if ($withSketching) { "#:package Kerf.Sketching@$sketchingVersion" }) -join "`r`n"
  "$directives`r`n#:property TargetFramework=net10.0`r`n#:property PublishAot=false`r`n" + $program | Set-Content -Encoding utf8 (Join-Path $file 'smoke.cs')
  Push-Location $file
  try { Invoke-Smoke 'A file-based app (dotnet run smoke.cs):' { dotnet run smoke.cs } } finally { Pop-Location }
  # Built for win-x64: the same IL, as the package has nothing for win-x64 of its own
  Invoke-Smoke 'A project built for win-x64:' { dotnet run --project (Join-Path $smoke 'smoke.csproj') -c Release -nologo -r win-x64 --no-self-contained }
  Test-PackageIl (Join-Path $smoke 'bin/Release/net10.0/win-x64') 'built for win-x64'
  # Built for Linux and macOS: the same IL again, which loads there (decision 2466). This machine has neither, so each
  # build's files are read, and run on Windows x64's runtime: the runtime identifier chose which of a package's assets
  # the app was given, and the app itself is built for any CPU, as the identifier would otherwise make osx-arm64's an
  # arm64 assembly, which an x64 process refuses
  foreach ($rid in 'linux-x64', 'osx-arm64') {
    $bin = Join-Path $smoke "bin-$rid"
    dotnet build (Join-Path $smoke 'smoke.csproj') -c Release -nologo -v q -r $rid --no-self-contained -p:UseAppHost=false -p:PlatformTarget=AnyCPU -o $bin
    if ($LASTEXITCODE) { throw "building the smoke test for $rid failed" }
    Invoke-Smoke "Built for ${rid}, run here on Windows x64's runtime (dotnet smoke.dll):" { dotnet (Join-Path $bin 'smoke.dll') }
    Test-PackageIl $bin "built for $rid"
  }
  # Published for win-x64 with PublishReadyToRun, as an application wanting ReadyToRun's startup is: the SDK compiles
  # Kerf's IL with the application, so the assemblies it publishes are ReadyToRun for x64, from the package's IL (they
  # name its symbol file), and are what the app loads
  $published = Join-Path $smoke 'published-readytorun'
  dotnet publish (Join-Path $smoke 'smoke.csproj') -c Release -nologo -v q -r win-x64 --self-contained false -p:PublishReadyToRun=true -o $published
  if ($LASTEXITCODE) { throw "publishing the smoke test ReadyToRun failed" }
  foreach ($p in $projects) {
    $built = Join-Path $published "$($p.Name).dll"
    $h = Get-PeHeader ([IO.File]::ReadAllBytes($built))
    if (-not (Test-ReadyToRunX64 $h)) { throw ("$($p.Name), published with PublishReadyToRun, isn't ReadyToRun for x64: machine 0x{0:X}, ReadyToRun {1}" -f $h.Machine, $h.ReadyToRun) }
    if ($h.Symbols -ne $p.Symbols) { throw "$($p.Name), published with PublishReadyToRun, names symbols $($h.Symbols), its package's IL $($p.Symbols)" }
    "  $($p.Name) published with PublishReadyToRun: ReadyToRun, machine 0x8664, PE32+, $((Get-Item $built).Length) bytes (the IL $((Get-Item $p.Target).Length)), naming symbols $($h.Symbols)"
  }
  $env:KERF_SMOKE_EXPECT = 'ReadyToRun'
  Invoke-Smoke 'Published for win-x64 with PublishReadyToRun:' { & (Join-Path $published 'smoke.exe') }
  if ($withSketching) {
    $distinct = @($bits | ForEach-Object { $_.Bits } | Sort-Object -Unique)
    if ($distinct.Count -ne 1) { throw "Kerf.Sketching's solved numbers differ between builds: $(($bits | ForEach-Object { "$($_.What) $($_.Bits)" }) -join '; ')" }
    "Kerf.Sketching solved the same numbers, to the bit, in all $($bits.Count) runs: $($distinct[0])"
  }
  # Setting a variable to '' has removed it already
  Remove-Item Env:KERF_SMOKE_EXPECT, Env:KERF_SMOKE_FROM, Env:KERF_SMOKE_SHOW, Env:KERF_SMOKE_CHECK, Env:KERF_SMOKE_MODELING -ErrorAction SilentlyContinue
}
"The packages are in $Out"
