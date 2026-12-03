# Builds the TubeCam Yak package and installs it into Rhino 8 for the current user.
# Usage: tools/install-package.ps1 [-Configuration Release] [-NoInstall]
# Output: artifacts/yak/tubecam-<version>-rh8_*-win.yak. Grasshopper cannot reload a loaded .gha,
# so restart Rhino afterwards (tools/restart-rhino.ps1) before checking the plug-in.
param(
    [string] $Configuration = 'Release',
    [switch] $NoInstall,
    [string] $Yak = 'C:\Program Files\Rhino 8\System\Yak.exe'
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$outDir = Join-Path $root 'artifacts\yak'
$stage = Join-Path $outDir 'stage'

# Windows PowerShell 5.1 turns native stderr output into a terminating error under 'Stop'; judge by exit code only.
function Invoke-Native([string] $exe, [string[]] $arguments, [switch] $IgnoreExitCode) {
    $previous = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try { & $exe @arguments | Out-Host }
    finally { $ErrorActionPreference = $previous }
    if (-not $IgnoreExitCode -and $LASTEXITCODE -ne 0) { throw "$exe $($arguments -join ' ') failed with exit code $LASTEXITCODE" }
}

$version = ([xml](Get-Content (Join-Path $root 'Directory.Build.props'))).Project.PropertyGroup.Version
if (-not $version) { throw 'No <Version> in Directory.Build.props' }

Invoke-Native 'dotnet' @('build', (Join-Path $root 'src\TubeCam.Gh\TubeCam.Gh.csproj'), '-c', $Configuration, '--nologo', '-v', 'q')
$binDir = Join-Path $root "src\TubeCam.Gh\bin\$Configuration\net8.0-windows"

if (Test-Path $outDir) { Remove-Item $outDir -Recurse -Force -Confirm:$false }
New-Item -ItemType Directory -Force $stage | Out-Null

# The .gha plus every library it needs; RhinoCommon and Grasshopper are excluded from the build output.
Get-ChildItem $binDir -File | Where-Object { $_.Extension -in '.gha', '.dll' } |
    Copy-Item -Destination $stage
(Get-Content (Join-Path $root 'packaging\manifest.yml') -Raw) -replace '(?m)^version: .*$', "version: $version" |
    Set-Content (Join-Path $stage 'manifest.yml') -Encoding utf8 -NoNewline

Push-Location $stage
try { Invoke-Native $Yak @('build', '--platform', 'win') }
finally { Pop-Location }

Move-Item (Join-Path $stage '*.yak') $outDir
$package = Get-ChildItem $outDir -Filter '*.yak' | Select-Object -First 1
Write-Output "Built $($package.FullName)"

if ($NoInstall) { return }

# Reinstalling the same version is refused, so remove any installed copy first.
Invoke-Native $Yak @('uninstall', 'tubecam') -IgnoreExitCode
Invoke-Native $Yak @('install', '--source', $outDir, 'tubecam', $version)
Write-Output "Installed tubecam $version into Rhino 8. Restart Rhino to load it."
