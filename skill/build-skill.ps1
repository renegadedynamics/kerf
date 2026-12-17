<#
.SYNOPSIS
Builds the kerf-cad skill for Claude from this repository: SKILL.md with the documents it refers to, as a zip and,
optionally, into the plugin marketplace repository.

.DESCRIPTION
The skill's source is skill/kerf-cad/SKILL.md and skill/plugin.json, kept here so they change with the API they
describe. Its documents are not copied into skill/: they are taken from where they live, at the commit being built:

  references/guide.md            modeling/docs/guide.md
  references/name-map.md         modeling/docs/name-map.md
  references/diagnostics.md      kernel/docs/api/diagnostics.md
  references/renames-<ver>.tsv   docs/name-map/renames/<ver>.tsv, if the release renamed anything; a patch release
                                 (x.y.z, z > 0) renames nothing, so it bundles its minor release's x.y.0.tsv
  LICENSE.txt                    modeling/LICENSE: the whole bundle is Apache-2.0 (the diagnostics list too: its
                                 author releases it so, beside the kernel's LGPL; decision 3143)

Checks first, and stops if any fails: SKILL.md's every `#:package Kerf.*@<version>` and plugin.json's version are the
packages' version (modeling/Directory.Build.props); every file SKILL.md links to is in the bundle; SKILL.md's
frontmatter has only the keys claude.ai accepts (name, description, license, compatibility, metadata, allowed-tools),
and its description is at most claude.ai's 200 characters (Claude Code takes 1,536).

Writes <Out>/kerf-cad-skill-<version>.zip, whose root is the folder kerf-cad/ (the layout claude.ai's upload and
~/.claude/skills/ both take). With -Marketplace, replaces <Marketplace>/plugins/kerf/ with the plugin (its
.claude-plugin/plugin.json and skills/kerf-cad/), leaving the marketplace's own files as they are; commit and tag
there by hand.

.EXAMPLE
powershell -NoProfile -File skill\build-skill.ps1 -Out C:\Users\me\source\nuget-release\0.12.1 -Marketplace ..\kerf-claude
#>
param(
    [Parameter(Mandatory)] [string] $Out,
    [string] $Marketplace
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$utf8 = New-Object System.Text.UTF8Encoding($false)
function Stop-Build([string] $why) { Write-Host "Stopping: $why"; exit 1 }

# The packages' version
[xml] $props = Get-Content (Join-Path $root 'modeling/Directory.Build.props') -Raw
$version = @($props.Project.PropertyGroup | ForEach-Object { $_.VersionPrefix } | Where-Object { $_ })[0]
if (-not $version) { Stop-Build 'no VersionPrefix in modeling/Directory.Build.props' }

$skillSource = Join-Path $root 'skill/kerf-cad/SKILL.md'
$skill = [IO.File]::ReadAllText($skillSource)

# Versions: every package line, and the plugin's manifest
$packages = [regex]::Matches($skill, '#:package (Kerf[.\w]*)@([^\s`]+)')
if ($packages.Count -eq 0) { Stop-Build 'SKILL.md names no #:package Kerf.*@version' }
foreach ($p in $packages) {
    if ($p.Groups[2].Value -ne $version) { Stop-Build "SKILL.md has $($p.Value), the packages are $version" }
}
$prose = [regex]::Matches($skill, '`Kerf\.Modeling`,\s*(\d+\.\d+\.\d+)')
foreach ($p in $prose) {
    if ($p.Groups[1].Value -ne $version) { Stop-Build "SKILL.md says the packages are $($p.Groups[1].Value), they are $version" }
}
$plugin = Get-Content (Join-Path $root 'skill/plugin.json') -Raw | ConvertFrom-Json
if ($plugin.version -ne $version) { Stop-Build "skill/plugin.json is version $($plugin.version), the packages are $version" }

# Frontmatter: the keys claude.ai takes, and the description's length
$front = [regex]::Match($skill, '\A---\r?\n(.*?)\r?\n---\r?\n', 'Singleline')
if (-not $front.Success) { Stop-Build 'SKILL.md does not start with its frontmatter' }
$allowed = 'name', 'description', 'license', 'compatibility', 'metadata', 'allowed-tools'
$description = ''
foreach ($line in ($front.Groups[1].Value -split '\r?\n')) {
    $key = [regex]::Match($line, '^([A-Za-z][\w-]*):')
    if (-not $key.Success) { continue }
    if ($allowed -notcontains $key.Groups[1].Value) { Stop-Build "SKILL.md's frontmatter has $($key.Groups[1].Value), which claude.ai refuses" }
    if ($key.Groups[1].Value -eq 'description') { $description = $line.Substring($key.Length).Trim() }
}
if ($description.Length -gt 200) { Stop-Build "the description is $($description.Length) characters; claude.ai's upload takes 200" }

# The bundle, in a fresh folder
$stage = Join-Path ([IO.Path]::GetTempPath()) ("kerf-skill-" + [Guid]::NewGuid().ToString('N'))
$bundle = Join-Path $stage 'kerf-cad'
$refs = Join-Path $bundle 'references'
New-Item -ItemType Directory -Force $refs | Out-Null
try {
    Copy-Item $skillSource (Join-Path $bundle 'SKILL.md')
    Copy-Item (Join-Path $root 'modeling/docs/guide.md') (Join-Path $refs 'guide.md')
    Copy-Item (Join-Path $root 'modeling/docs/name-map.md') (Join-Path $refs 'name-map.md')
    Copy-Item (Join-Path $root 'kernel/docs/api/diagnostics.md') (Join-Path $refs 'diagnostics.md')
    # A patch release renames nothing: it bundles its minor release's renames (0.12.1 those of 0.12.0)
    $renamesVersion = $version -replace '^(\d+\.\d+)\.\d+', '$1.0'
    $renames = Join-Path $root "docs/name-map/renames/$renamesVersion.tsv"
    if (Test-Path $renames) { Copy-Item $renames (Join-Path $refs "renames-$renamesVersion.tsv") }
    # The licence: everything in the bundle is Apache-2.0, as Kerf.Modeling (decision 3143)
    Copy-Item (Join-Path $root 'modeling/LICENSE') (Join-Path $bundle 'LICENSE.txt')

    # Every relative link in SKILL.md is a file in the bundle
    foreach ($link in [regex]::Matches($skill, '\]\(([^)#:]+)\)')) {
        $target = $link.Groups[1].Value
        if (-not (Test-Path (Join-Path $bundle $target))) { Stop-Build "SKILL.md links to $target, which isn't in the bundle" }
    }

    New-Item -ItemType Directory -Force $Out | Out-Null
    $zip = Join-Path (Resolve-Path $Out).Path "kerf-cad-skill-$version.zip"
    if (Test-Path $zip) { Remove-Item $zip }
    # Entries named with '/', which Compress-Archive in Windows PowerShell doesn't do
    Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
    $archive = [IO.Compression.ZipFile]::Open($zip, [IO.Compression.ZipArchiveMode]::Create)
    try {
        foreach ($file in Get-ChildItem -Recurse -File $bundle | Sort-Object FullName) {
            $name = 'kerf-cad/' + $file.FullName.Substring($bundle.Length + 1).Replace([IO.Path]::DirectorySeparatorChar, '/')
            [void][IO.Compression.ZipFileExtensions]::CreateEntryFromFile($archive, $file.FullName, $name)
        }
    }
    finally { $archive.Dispose() }
    Write-Host "Wrote $zip"

    if ($Marketplace) {
        $mp = (Resolve-Path $Marketplace).Path
        if (-not (Test-Path (Join-Path $mp '.claude-plugin/marketplace.json'))) { Stop-Build "$mp has no .claude-plugin/marketplace.json" }
        $pluginDir = Join-Path $mp 'plugins/kerf'
        if (Test-Path $pluginDir) { Remove-Item -Recurse -Force $pluginDir }
        New-Item -ItemType Directory -Force (Join-Path $pluginDir '.claude-plugin'), (Join-Path $pluginDir 'skills') | Out-Null
        Copy-Item (Join-Path $root 'skill/plugin.json') (Join-Path $pluginDir '.claude-plugin/plugin.json')
        Copy-Item -Recurse $bundle (Join-Path $pluginDir 'skills/kerf-cad')
        $commit = (git -C $root rev-parse --short=9 HEAD)
        [IO.File]::WriteAllText((Join-Path $pluginDir 'BUILT-FROM.txt'), "Kerf $version, built from commit $commit by skill/build-skill.ps1.`nDon't edit here: change the Kerf repository and build again.`n", $utf8)
        Write-Host "Wrote $pluginDir (Kerf $version, $commit)"
    }
}
finally {
    Remove-Item -Recurse -Force $stage
}
