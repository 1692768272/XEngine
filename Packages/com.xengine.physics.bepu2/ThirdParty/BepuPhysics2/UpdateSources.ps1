# Sync BepuUtilities and BepuPhysics from a local bepuphysics2 checkout into this folder.
#
# Usage: powershell -File UpdateSources.ps1 <path-to-bepuphysics2-checkout>
#
# IMPORTANT: XEngine maintains local modifications to these sources (see PATCHES.md). This script
# overwrites them, so commit first and capture the patch set before moving to a new version:
#
#   1. git -C <checkout> checkout <vendored commit, see README.md>
#   2. powershell -File UpdateSources.ps1 <checkout>; git add -A -- .     # live tree = pristine upstream
#   3. git diff --cached -R --output=<temp>/xengine.diff -- .             # exactly our patches
#   4. git -C <checkout> checkout <new version>
#   5. powershell -File UpdateSources.ps1 <checkout>; git add -A -- .
#   6. git apply --3way <temp>/xengine.diff                               # replay, then compare with PATCHES.md
#
# Only .cs files are copied. Files upstream removed are deleted here together with their .meta;
# the .asmdef and .meta files of everything else are left alone.
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [string]$BepuSrc
)

$ErrorActionPreference = 'Stop'

if (-not (Test-Path -LiteralPath $BepuSrc -PathType Container)) {
    Write-Error "Directory '$BepuSrc' not found."
    exit 1
}

$srcRoot = (Resolve-Path -LiteralPath $BepuSrc).ProviderPath
$destRoot = $PSScriptRoot
$projects = @('BepuUtilities', 'BepuPhysics')

foreach ($project in $projects) {
    if (-not (Test-Path -LiteralPath (Join-Path $srcRoot $project) -PathType Container)) {
        Write-Error "Could not find '$project' under '$BepuSrc'."
        exit 1
    }
}

function Get-Sources([string]$root) {
    $sources = @{}
    foreach ($file in Get-ChildItem -LiteralPath $root -Recurse -File -Filter '*.cs') {
        $relative = $file.FullName.Substring($root.Length).TrimStart('\', '/')
        if ($relative -match '^(obj|bin)[\\/]') { continue }
        $sources[$relative] = $file
    }
    return $sources
}

$fileCount = 0
$lineCount = 0
$byteCount = 0
$missingMetas = @()

foreach ($project in $projects) {
    $from = Join-Path $srcRoot $project
    $to = Join-Path $destRoot $project
    New-Item -ItemType Directory -Force -Path $to | Out-Null

    $upstream = Get-Sources $from
    $live = Get-Sources $to

    foreach ($relative in $live.Keys) {
        if ($upstream.ContainsKey($relative)) { continue }
        Write-Host "  removed upstream: $project/$relative"
        Remove-Item -LiteralPath $live[$relative].FullName -Force
        $meta = $live[$relative].FullName + '.meta'
        if (Test-Path -LiteralPath $meta) { Remove-Item -LiteralPath $meta -Force }
    }

    foreach ($relative in $upstream.Keys) {
        $target = Join-Path $to $relative
        New-Item -ItemType Directory -Force -Path (Split-Path -Parent $target) | Out-Null
        Copy-Item -LiteralPath $upstream[$relative].FullName -Destination $target -Force
        $fileCount++
        $byteCount += $upstream[$relative].Length
        $lineCount += [System.IO.File]::ReadAllLines($upstream[$relative].FullName).Length
        if (-not (Test-Path -LiteralPath ($target + '.meta'))) { $missingMetas += "$project/$relative" }
    }
}

Copy-Item -LiteralPath (Join-Path $srcRoot 'LICENSE.md') -Destination (Join-Path $destRoot 'LICENSE.md') -Force

$version = ([xml](Get-Content -LiteralPath (Join-Path $srcRoot 'CommonSettings.props') -Raw)).Project.PropertyGroup.Version
$commit = 'unknown (not a git checkout)'
$when = ''
if (Test-Path -LiteralPath (Join-Path $srcRoot '.git')) {
    # Windows PowerShell turns anything git writes to stderr into an exception under 'Stop'.
    $ErrorActionPreference = 'Continue'
    $commit = (& git -C $srcRoot rev-parse HEAD 2>$null)
    $when = (& git -C $srcRoot log -1 --format=%cI 2>$null)
    if (& git --no-optional-locks -C $srcRoot status --porcelain -- $projects 2>$null) {
        Write-Warning 'The checkout has local changes; the vendored copy is not the commit below.'
    }
    $ErrorActionPreference = 'Stop'
}

Write-Host ''
Write-Host 'Sources overwritten. Update README.md with:'
Write-Host "  Version:   $version"
Write-Host "  Commit:    $commit ($when)"
Write-Host "  Size:      $fileCount files, $lineCount lines, $byteCount bytes"
if ($missingMetas.Count -gt 0) {
    Write-Host "  $($missingMetas.Count) file(s) need a .meta (the editor skips package files without one)."
}
Write-Host ''
Write-Host 'The XEngine patches are gone from the live tree now. Replay every entry of PATCHES.md, check that'
Write-Host '`rg "XENGINE:" BepuUtilities BepuPhysics` lists all of them, then build the projects in ../../Build~.'
