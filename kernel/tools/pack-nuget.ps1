<#
.SYNOPSIS
  Packs Kerf: the kernel's four assemblies and the modelling layer over them, as NuGet packages, ready for nuget.org.
.DESCRIPTION
  Kerf.Kernel.Foundation, Kerf.Kernel.ModelingData, Kerf.Kernel.ModelingAlgorithms and Kerf.Kernel.DataExchange, then the modelling layer,
  Kerf.Modeling, which calls the kernel directly (unit 10B: no native code, no forwarding layer), in Release with symbol
  packages, each depending on the one below at the same version. The repository's committed HEAD is copied (git
  archive) into a work folder and built there, so nothing is written into the checkout.

  Each package carries two builds of its assembly (unit 16A). In lib/net10.0, the plain IL build, IL only and for any
  CPU, which .NET loads on every platform, with the XML docs. In runtimes/win-x64/lib/net10.0, the same IL compiled ahead
  of time (ReadyToRun) for win-x64, which NuGet and .NET pick in its place on Windows x64, in an app built for no runtime
  as in one built for win-x64. It cut the opening of Bento's example workbook by about a third (unit 9E,
  docs/performance.md); Directory.Build.props says what else it compiles in (unit 11C). A ReadyToRun image is tied to
  its platform, and .NET elsewhere refuses it rather than ignoring its code: 0.3.0 to 0.6.0 put the win-x64 build in lib
  alone, and Linux and macOS threw BadImageFormatException (decision 2466). Each project is built, then published with
  PublishReadyToRun from the same IL (for any CPU, so the two builds are one compilation and share a symbol file), and
  packed without building again, the ReadyToRun assembly added under runtimes.

  Each package is then read back: lib's assembly must be IL only for any CPU, runtimes' ReadyToRun for x64, each the
  file built, both with the symbol file the symbol package carries. Then the packages are checked as a consumer gets them:
  a new console project restores Kerf.Modeling from the output folder (and nuget.org), into a package folder of its own
  so no cached copy stands in, and runs a smoke test: a filleted, drilled box written to STEP and glTF and read back,
  with no native library in its output. The smoke test says which file each Kerf assembly was loaded from and whether it
  is ReadyToRun: on Windows x64 it must be the ReadyToRun build, from runtimes\win-x64\lib\net10.0 in an app built for no
  runtime, from a project and from a file-based app (dotnet run smoke.cs), and from the app's own folder in one built for
  win-x64. Builds for linux-x64 and osx-arm64 must get lib's IL.
.PARAMETER Suffix
  A prerelease label after the projects' VersionPrefix (kernel/ and modeling/Directory.Build.props, which must agree):
  preview.1 gives, say, 0.7.0-preview.1. Without it, the release.
.PARAMETER Out
  The folder for the packages; nuget-release\<version> beside the repository if not given.
.PARAMETER Work
  A folder for the copies and the build; a new temporary folder if not given.
.PARAMETER SkipVerify
  Don't run the smoke test (the packages are still read back).
.PARAMETER NoReadyToRun
  Pack the IL build alone, in lib.
#>
param(
  [string] $Suffix = '',
  [string] $Out = '',
  [string] $Work = (Join-Path ([IO.Path]::GetTempPath()) ('occtnet-pack-' + [guid]::NewGuid().ToString('N'))),
  [switch] $SkipVerify,
  [switch] $NoReadyToRun
)
$ErrorActionPreference = 'Stop'

# The version is the projects' VersionPrefix, which kernel/ and modeling/ must agree on, and the label after it
$prefixes = @('kernel', 'modeling') | ForEach-Object {
  $props = [xml](Get-Content (Join-Path $PSScriptRoot "..\..\$_\Directory.Build.props") -Raw)
  @($props.Project.PropertyGroup | ForEach-Object { $_.VersionPrefix } | Where-Object { $_ })[0]
}
if (-not $prefixes[0] -or $prefixes[0] -ne $prefixes[1]) { throw "kernel's VersionPrefix ($($prefixes[0])) and modeling's ($($prefixes[1])) must be set and agree" }
$version = "$($prefixes[0])$(if ($Suffix) { "-$Suffix" })"
if (-not $Out) { $Out = Join-Path $PSScriptRoot "..\..\..\nuget-release\$version" }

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

# IL only, for any CPU: what .NET loads on every platform
function Test-IlOnly($h) { $h.Machine -eq 0x14C -and -not $h.Pe32Plus -and ($h.CorFlags -band 3) -eq 1 -and -not $h.ReadyToRun }
# ReadyToRun for win-x64
function Test-ReadyToRunX64($h) { $h.Machine -eq 0x8664 -and $h.Pe32Plus -and $h.ReadyToRun }

$commit =(git -C $PSScriptRoot rev-parse HEAD).Trim()
$properties = @('-c', 'Release', '-nologo', "-p:VersionSuffix=$Suffix", '-p:ContinuousIntegrationBuild=true', "-p:RepositoryCommit=$commit")
$b3dProperties = @("-p:KerfKernelRoot=$occt/")
$projects = @(
  foreach ($p in 'Kerf.Kernel.Foundation', 'Kerf.Kernel.ModelingData', 'Kerf.Kernel.ModelingAlgorithms', 'Kerf.Kernel.DataExchange') {
    @{ Name = $p; Path = (Join-Path $occt "src/$p/$p.csproj"); Extra = @() }
  }
  foreach ($p in 'Kerf.Modeling') {
    @{ Name = $p; Path = (Join-Path $b3d "src/$p/$p.csproj"); Extra = $b3dProperties }
  }
)
foreach ($p in $projects) {
  dotnet build $p.Path @properties @($p.Extra)
  if ($LASTEXITCODE) { throw "building $($p.Name) failed" }
  $p.Target = (dotnet msbuild $p.Path -nologo -getProperty:TargetPath -p:Configuration=Release "-p:VersionSuffix=$Suffix" @($p.Extra)).Trim()
  $h = Get-PeHeader ([IO.File]::ReadAllBytes($p.Target))
  if (-not (Test-IlOnly $h)) { throw ("$($p.Target) isn't IL only for any CPU: machine 0x{0:X}, CLI flags 0x{1:X}" -f $h.Machine, $h.CorFlags) }
  $p.Symbols = $h.Symbols
}
# Packed with each project: its ReadyToRun assembly under runtimes, when it has one
$packTargets = Join-Path $Work 'readytorun.targets'
@'
<Project>
  <PropertyGroup Condition="'$(KerfReadyToRunFolder)' != ''">
    <TargetsForTfmSpecificContentInPackage>$(TargetsForTfmSpecificContentInPackage);KerfReadyToRunInPackage</TargetsForTfmSpecificContentInPackage>
  </PropertyGroup>
  <Target Name="KerfReadyToRunInPackage">
    <Error Condition="!Exists('$(KerfReadyToRunFolder)$(AssemblyName).dll')" Text="No ReadyToRun build of $(AssemblyName) in $(KerfReadyToRunFolder)" />
    <ItemGroup>
      <TfmSpecificPackageFile Include="$(KerfReadyToRunFolder)$(AssemblyName).dll" PackagePath="runtimes/win-x64/lib/$(TargetFramework)" />
    </ItemGroup>
  </Target>
</Project>
'@ | Set-Content -Encoding utf8 $packTargets
if (-not $NoReadyToRun) {
  # From the IL lib carries, so the symbol package serves both: for any CPU, as the plain build is, rather than the x64 a
  # runtime identifier implies, and in the plain build's folders rather than ones named for win-x64, which the symbol
  # file records, so the compiler is given the same inputs and the same assembly is compiled ahead of time
  foreach ($p in $projects) {
    $p.ReadyToRun = Join-Path $Work "readytorun/$($p.Name)/"
    dotnet publish $p.Path @properties @($p.Extra) -r win-x64 --self-contained false -p:PlatformTarget=AnyCPU -p:AppendRuntimeIdentifierToOutputPath=false -p:PublishReadyToRun=true -o $p.ReadyToRun
    if ($LASTEXITCODE) { throw "compiling $($p.Name) ahead of time failed" }
    $h = Get-PeHeader ([IO.File]::ReadAllBytes((Join-Path $p.ReadyToRun "$($p.Name).dll")))
    if (-not (Test-ReadyToRunX64 $h)) { throw "$($p.Name)'s ReadyToRun build isn't ReadyToRun for x64" }
    if ($h.Symbols -ne $p.Symbols) { throw "$($p.Name)'s ReadyToRun build names symbols $($h.Symbols), its IL build $($p.Symbols): not one compilation" }
  }
  foreach ($p in $projects) {
    $h = Get-PeHeader ([IO.File]::ReadAllBytes($p.Target))
    if (-not (Test-IlOnly $h) -or $h.Symbols -ne $p.Symbols) { throw "publishing ahead of time changed $($p.Target)" }
  }
}
foreach ($p in $projects) {
  $readyToRun = if ($NoReadyToRun) { @() } else { @("-p:CustomAfterMicrosoftCommonTargets=$packTargets", "-p:KerfReadyToRunFolder=$($p.ReadyToRun)") }
  dotnet pack $p.Path @properties @($p.Extra) @readyToRun --no-build -o $Out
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
  $zip = [IO.Compression.ZipFile]::OpenRead((Join-Path $Out "$($p.Name).$version.nupkg"))
  try {
    $lib = "lib/net10.0/$($p.Name)"
    $runtimes = "runtimes/win-x64/lib/net10.0/$($p.Name).dll"
    $expected = @("$lib.dll", "$lib.xml") + @(if (-not $NoReadyToRun) { $runtimes })
    $assemblies = @($zip.Entries | Where-Object { $_.FullName -match '\.(dll|xml|pdb)$' -and $_.FullName -ne '[Content_Types].xml' } | ForEach-Object { $_.FullName })
    if (Compare-Object $expected $assemblies) { throw "$($p.Name)'s package carries $($assemblies -join ', '), not $($expected -join ', ')" }
    $il = Read-Entry $zip "$lib.dll"
    $h = Get-PeHeader $il
    if (-not (Test-IlOnly $h)) { throw "$lib.dll in its package isn't IL only for any CPU" }
    if ((Get-Hash $il) -ne (Get-Hash ([IO.File]::ReadAllBytes($p.Target)))) { throw "$lib.dll in its package isn't the IL build" }
    $line = "$($p.Name): lib IL only, machine 0x14C, CLI flags 0x$('{0:X}' -f $h.CorFlags)"
    if (-not $NoReadyToRun) {
      $r2r = Read-Entry $zip $runtimes
      $h = Get-PeHeader $r2r
      if (-not (Test-ReadyToRunX64 $h)) { throw "$runtimes in its package isn't ReadyToRun for x64" }
      if ((Get-Hash $r2r) -ne (Get-Hash ([IO.File]::ReadAllBytes((Join-Path $p.ReadyToRun "$($p.Name).dll"))))) { throw "$runtimes in its package isn't the ReadyToRun build" }
      $line += "; runtimes/win-x64 ReadyToRun, machine 0x8664, CLI flags 0x$('{0:X}' -f $h.CorFlags); both name symbols $($h.Symbols)"
    }
    $line
  }
  finally { $zip.Dispose() }
  $symbols = [IO.Compression.ZipFile]::OpenRead((Join-Path $Out "$($p.Name).$version.snupkg"))
  try {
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
  @"
<?xml version="1.0" encoding="utf-8"?>
<configuration>
  <config><add key="globalPackagesFolder" value="packages" /></config>
  <packageSources>
    <clear />
    <add key="release" value="$Out" />
    <add key="nuget.org" value="https://api.nuget.org/v3/index.json" />
  </packageSources>
</configuration>
"@ | Set-Content -Encoding utf8 (Join-Path $smoke 'nuget.config')
  @"
<Project Sdk="Microsoft.NET.Sdk">
  <PropertyGroup>
    <OutputType>Exe</OutputType>
    <TargetFramework>net10.0</TargetFramework>
    <Nullable>enable</Nullable>
    <ImplicitUsings>enable</ImplicitUsings>
  </PropertyGroup>
  <ItemGroup>
    <PackageReference Include="Kerf.Modeling" Version="$version" />
  </ItemGroup>
</Project>
"@ | Set-Content -Encoding utf8 (Join-Path $smoke 'smoke.csproj')
  $program = @'
using System.Reflection;
using System.Reflection.PortableExecutable;
using System.Runtime.Loader;
using Kerf.Modeling;

Part rounded = Operations.Fillet(new Box(10, 10, 10).Edges(), 1).Value;
Part part = rounded - new Cylinder(2, 20);
var step = new MemoryStream();
if (!Exporters3D.ExportStep(part, step).IsSuccess) throw new Exception("STEP export failed");
step.Position = 0;
var fromStep = Importers.ImportStep(step).Value;
if (Math.Abs(fromStep.Volume - part.Volume) > 1e-6 * part.Volume) throw new Exception($"STEP volume {fromStep.Volume} for {part.Volume}");
var gltf = new MemoryStream();
if (!Exporters3D.ExportGltf(part, gltf, new GltfExportOptions { Binary = true }).IsSuccess) throw new Exception("glTF export failed");
gltf.Position = 0;
var fromGltf = Importers.ImportGltf(gltf).Value;
if (fromGltf.Faces().Count == 0) throw new Exception("glTF read back no faces");
// Which file each Kerf assembly came from, and what its headers say: KERF_SMOKE_EXPECT is ReadyToRun or IL, and
// KERF_SMOKE_FROM the folder, under the app's, it must come from
var expectReadyToRun = Environment.GetEnvironmentVariable("KERF_SMOKE_EXPECT") == "ReadyToRun";
var expectFrom = Environment.GetEnvironmentVariable("KERF_SMOKE_FROM") ?? "";
foreach (var name in new[] { "Kerf.Kernel.Foundation", "Kerf.Kernel.ModelingData", "Kerf.Kernel.ModelingAlgorithms", "Kerf.Kernel.DataExchange", "Kerf.Modeling" })
{
    var assembly = AssemblyLoadContext.Default.LoadFromAssemblyName(new AssemblyName(name));
    using var pe = new PEReader(File.OpenRead(assembly.Location));
    var readyToRun = pe.PEHeaders.CorHeader!.ManagedNativeHeaderDirectory.Size > 0;
    var from = Path.GetRelativePath(AppContext.BaseDirectory, Path.GetDirectoryName(assembly.Location)!);
    Console.WriteLine($"  {name}: {(readyToRun ? "ReadyToRun" : "IL only")}, machine {pe.PEHeaders.CoffHeader.Machine}, CLI flags {pe.PEHeaders.CorHeader.Flags}, from {assembly.Location}");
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
    public static double Volume() => (Operations.Fillet(new Box(10, 10, 10).Edges(), 1).Value - new Cylinder(2, 20)).Volume;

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
  $program | Set-Content -Encoding utf8 (Join-Path $smoke 'Program.cs')
  # Built for no runtime: Windows x64 runs the ReadyToRun build from runtimes\win-x64\lib\net10.0, unless there is none
  $env:KERF_SMOKE_EXPECT = if ($NoReadyToRun) { 'IL' } else { 'ReadyToRun' }
  $env:KERF_SMOKE_FROM = if ($NoReadyToRun) { '' } else { 'runtimes\win-x64\lib\net10.0' }
  'A project built for no runtime:'
  dotnet run --project (Join-Path $smoke 'smoke.csproj') -c Release -nologo
  if ($LASTEXITCODE) { throw "the smoke test failed" }
  $native = Get-ChildItem -Recurse (Join-Path $smoke 'bin') -Include 'b3docct.dll', 'TK*.dll'
  if ($native) { throw "native libraries in the smoke test's output: $($native.Name -join ', ')" }
  # The same as a file-based app, which is built for no runtime too, beside the project rather than in it; as the guide
  # has one, without the native compiler's package
  $file = Join-Path $Work 'smoke-file'
  New-Item -ItemType Directory -Force $file | Out-Null
  Copy-Item (Join-Path $smoke 'nuget.config'), (Join-Path $smoke 'global.json') $file
  "#:package Kerf.Modeling@$version`r`n#:property TargetFramework=net10.0`r`n#:property PublishAot=false`r`n" + $program | Set-Content -Encoding utf8 (Join-Path $file 'smoke.cs')
  'A file-based app (dotnet run smoke.cs):'
  Push-Location $file
  try { dotnet run smoke.cs } finally { Pop-Location }
  if ($LASTEXITCODE) { throw "the file-based smoke test failed" }
  # Built for win-x64, NuGet gives the app the runtimes build in place of lib's, in the app's own folder
  $env:KERF_SMOKE_FROM = ''
  'A project built for win-x64:'
  dotnet run --project (Join-Path $smoke 'smoke.csproj') -c Release -nologo -r win-x64 --no-self-contained
  if ($LASTEXITCODE) { throw "the smoke test for win-x64 failed" }
  # Built for Linux and macOS, NuGet gives the app lib's IL, which loads there (decision 2466): it can't run here, so
  # the assemblies it would load are read
  foreach ($rid in 'linux-x64', 'osx-arm64') {
    $bin = Join-Path $smoke "bin-$rid"
    dotnet build (Join-Path $smoke 'smoke.csproj') -c Release -nologo -v q -r $rid --no-self-contained -p:UseAppHost=false -o $bin
    if ($LASTEXITCODE) { throw "building the smoke test for $rid failed" }
    foreach ($p in $projects) {
      $built = [IO.File]::ReadAllBytes((Join-Path $bin "$($p.Name).dll"))
      if (-not (Test-IlOnly (Get-PeHeader $built)) -or (Get-Hash $built) -ne (Get-Hash ([IO.File]::ReadAllBytes($p.Target)))) { throw "$($p.Name) for $rid isn't lib's IL" }
    }
    "Built for ${rid}: the five assemblies are lib's IL, for any CPU"
  }
  # Setting a variable to '' has removed it already
  Remove-Item Env:KERF_SMOKE_EXPECT, Env:KERF_SMOKE_FROM -ErrorAction SilentlyContinue
}
"The packages are in $Out"
